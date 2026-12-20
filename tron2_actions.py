"""Carton skill controls and measured USD playback for the interactive GUI."""

import json
import subprocess
import sys
import tempfile
from pathlib import Path
from time import monotonic

import numpy as np
from omni import ui
from pxr import Tf, Usd, UsdGeom

from tron2_usd import ROBOT, set_pose


class Replay:
    def __init__(self, path, rig):
        self.source = Usd.Stage.Open(str(path))
        if not self.source or self.source.GetEndTimeCode() <= 0:
            raise ValueError("Expected a recorded lift_carton transfer")
        self.rate = self.source.GetTimeCodesPerSecond()
        self.end = self.source.GetEndTimeCode()
        self.links = {
            n: self.source.GetPrimAtPath(f"{ROBOT}/{n}") for n in rig.robot.parts
        }
        self.box = self.source.GetPrimAtPath("/World/Objects/carton")
        for prim in (*self.links.values(), self.box):
            if (
                not prim
                or prim.GetAttribute("xformOp:translate").GetNumTimeSamples() < 3
            ):
                raise ValueError("Incomplete TRON2 replay")
        base = UsdGeom.Xformable(self.links["base_Link"]).ComputeLocalToWorldTransform(
            0.0
        )
        if not np.allclose(np.array(base).T, rig.robot.base, atol=1e-5):
            raise ValueError("Replay base does not match the viewer mount")

    def read(self, seconds):
        t = min(seconds * self.rate, self.end)
        cache = UsdGeom.XformCache(t)
        world = {
            n: np.asarray(cache.GetLocalToWorldTransform(prim)).T
            for n, prim in self.links.items()
        }
        box = cache.GetLocalToWorldTransform(self.box).RemoveScaleShear()
        return world, np.asarray(box).T, t >= self.end


class Actions:
    def __init__(self, stage, edits, rig, refresh, args, env):
        self.stage, self.edits, self.rig, self.refresh = stage, edits, rig, refresh
        self.args, self.env = args, env
        self.recording = args.replay
        self.movie = self.child = self.temp = None
        self.playing = False
        self.outcome = ""
        self.status = ui.Label("Skills", name="title", height=21, identifier="status")
        with ui.HStack(height=42, spacing=5):
            self.pose = ui.Button(
                "Touch carton",
                name="skill",
                identifier="touch_carton",
                clicked_fn=self.grip,
                tooltip="Kinematic contact preview. Reset to open both hands.",
            )
            self.run = ui.Button(
                "Run & play",
                name="skill",
                identifier="run_carton",
                clicked_fn=self.launch,
                tooltip="Requires --xml and a fresh TRON2-Mani-Sim guest. Plays the measured result when ready.",
            )
            self.play = ui.Button(
                "Replay",
                name="skill",
                identifier="replay",
                clicked_fn=self.toggle,
                tooltip="Play or pause a recorded transfer supplied by --replay or Run & play.",
            )

    def select(self, scene):
        self.scene = scene
        self.close()
        self.outcome = ""

    def controls(self):
        carton = self.scene == "lift_carton"
        self.pose.enabled = carton and not self.child
        self.run.enabled = carton and bool(self.args.xml) and not self.child
        self.play.enabled = carton and bool(self.recording) and not self.child
        self.play.text = (
            "Pause" if self.playing else "Resume" if self.movie else "Replay"
        )

    def close(self):
        if self.child:
            self.child.terminate()
            try:
                self.child.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.child.kill()
                self.child.wait()
            self.child = None
            self.log.close()
        self.movie = None
        self.playing = False
        self.controls()
        self.status.text = (
            "Skills  /  Carton"
            if self.scene == "lift_carton"
            else "Manual control only"
        )

    def dispose(self):
        self.close()
        if self.temp:
            self.temp.cleanup()

    def grip(self):
        self.close()
        self.edits.Clear()
        self.rig.write(self.stage, self.edits, self.rig.grip)
        self.status.text = "Kinematic contact preview"
        self.refresh()

    def toggle(self):
        if not self.movie:
            try:
                self.movie = Replay(self.recording, self.rig)
            except (Tf.ErrorException, RuntimeError, ValueError, OSError) as exc:
                self.error(exc)
                return
            self.elapsed = 0.0
        self.playing = not self.playing
        if self.playing:
            self.start = monotonic() - self.elapsed
        self.status.text = "Playing  " + self.outcome if self.playing else "Paused"
        self.controls()

    def launch(self):
        self.close()
        if self.temp:
            self.temp.cleanup()
        self.recording = self.args.replay
        self.temp = tempfile.TemporaryDirectory(prefix="tron2-carton-")
        folder = Path(self.temp.name)
        self.log = (folder / "simulation.log").open("w+")
        a = self.args
        command = [
            sys.executable,
            "-B",
            "-m",
            "tron2_scene",
            str(a.revobench),
            str(a.description),
            "--mode",
            "run",
            "--physics-only",
            "--xml",
            str(a.xml),
            "--base-y",
            str(a.base_y),
            "--state-port",
            str(a.state_port),
            "--control-port",
            str(a.control_port),
            "--output",
            str(folder / "measured.usdc"),
        ]
        self.child = subprocess.Popen(
            command, env=self.env, stdout=self.log, stderr=subprocess.STDOUT
        )
        self.status.text = "Simulating…  Reset to cancel"
        self.controls()

    def error(self, exc):
        self.close()
        print("TRON2 GUI:", str(exc), flush=True)
        self.status.text = str(exc)[:48]
        self.status.tooltip = str(exc)

    def update(self):
        if self.child and self.child.poll() is not None:
            result = self.child.returncode
            self.child = None
            self.log.seek(0)
            lines = self.log.readlines()
            self.log.close()
            report = next(
                (
                    json.loads(s.split(" ", 1)[1])
                    for s in lines
                    if s.startswith("SCENE_RESULT ")
                ),
                None,
            )
            if not report:
                print("".join(lines[-18:]), flush=True)
                raise RuntimeError("Simulation failed. Check VM and terminal.")
            self.outcome = (
                "Transfer passed"
                if result == 0 and report.get("transfer_passed")
                else "Transfer failed"
            )
            self.recording = Path(self.temp.name) / "measured.usdc"
            self.toggle()
        if not self.playing:
            return False
        self.elapsed = monotonic() - self.start
        world, box, done = self.movie.read(self.elapsed)
        self.rig.q = self.rig.angles(world)
        self.rig.draw(self.stage, self.edits, world)
        with Usd.EditContext(self.stage, self.edits):
            set_pose(self.stage.GetPrimAtPath("/World/Objects/carton"), box)
        if done:
            self.close()
            self.status.text = self.outcome or "Replay finished"
        return True
