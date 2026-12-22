"""Task controls and USD playback for the interactive GUI."""

import json
import subprocess
import sys
import tempfile
from pathlib import Path
from time import monotonic

import numpy as np
from omni import ui
from pxr import Tf, Usd, UsdGeom

from revobench_tron2.assembly import ROBOT, set_pose
from revobench_tron2.gui.clip import SkillClip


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
        self.recorded_scene = args.task
        self.movie = self.child = self.temp = None
        self.playing = False
        self.outcome = ""
        self.status = ui.Label("Skills", name="title", height=21, identifier="status")
        with ui.HStack(height=42, spacing=5):
            self.pose = ui.Button(
                "Touch carton",
                name="skill",
                identifier="touch_carton",
                clicked_fn=self.first_action,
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

    def first_action(self):
        if self.scene == "lift_carton":
            self.grip()
        else:
            self.launch(live=True)

    def controls(self):
        carton = self.scene == "lift_carton"
        arm = "ServoP" if self.args.arm_mode == "servop" else "ServoJ"
        guest = "a reusable HIL_POOL=1 VM" if self.args.pool_guest else "a fresh VM"
        self.pose.enabled = (carton or bool(self.args.xml)) and not self.child
        self.pose.text = "Touch carton" if carton else "Run VM"
        self.pose.tooltip = (
            "Kinematic carton grasp"
            if carton
            else f"{arm} dynamics with {guest} and --xml"
        )
        self.run.enabled = (not carton or bool(self.args.xml)) and not self.child
        self.run.text = "Run & play" if carton else "Auto skill"
        self.run.tooltip = (
            f"{arm} requires --xml and {guest}"
            if carton
            else "Run the native reference and play the TRON2 kinematic adaptation"
        )
        self.play.enabled = (
            self.scene == self.recorded_scene
            and bool(self.recording)
            and not self.child
        )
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
            else "Skills  /  Kinematic preview"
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
                self.movie = (
                    Replay(self.recording, self.rig)
                    if self.scene == "lift_carton"
                    else SkillClip(self.recording, self.scene, self.rig)
                )
                if isinstance(self.movie, SkillClip):
                    self.outcome = self.movie.outcome
                self.edits.Clear()
            except (Tf.ErrorException, RuntimeError, ValueError, OSError) as exc:
                self.error(exc)
                return
            self.elapsed = 0.0
        self.playing = not self.playing
        if self.playing:
            self.start = monotonic() - self.elapsed
        self.status.text = "Playing  " + self.outcome if self.playing else "Paused"
        self.controls()

    def launch(self, live=False):
        self.close()
        if self.temp:
            self.temp.cleanup()
        self.recording = self.args.replay
        self.recorded_scene = self.args.task
        self.temp = tempfile.TemporaryDirectory(prefix="tron2-skill-")
        folder = Path(self.temp.name)
        self.log = (folder / "simulation.log").open("w+")
        a = self.args
        command = [
            sys.executable,
            "-B",
            "-u",
            "-m",
            "revobench_tron2",
            str(a.revobench),
            str(a.description),
            "--mode",
            "run" if live or self.scene == "lift_carton" else "skill",
            "--task",
            self.scene,
            "--text",
            a.text,
            "--faces",
            *map(str, a.faces),
            "--physics-only",
            *(
                ["--pool-guest"]
                if a.pool_guest and (live or self.scene == "lift_carton")
                else []
            ),
            *(["--xml", str(a.xml)] if a.xml else []),
            "--base-y",
            str(a.base_y),
            "--arm-mode",
            a.arm_mode,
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
                    json.loads(s.partition("SCENE_RESULT ")[2])
                    for s in lines
                    if "SCENE_RESULT {" in s
                ),
                None,
            )
            if not report:
                print("".join(lines[-18:]), flush=True)
                raise RuntimeError("Simulation failed. Check VM and terminal.")
            if "controller_error" in report:
                self.error(RuntimeError(report["controller_error"]["message"]))
                return False
            self.outcome = (
                "Transfer passed"
                if result == 0 and report.get("transfer_passed")
                else "Transfer failed"
            )
            if self.scene != "lift_carton":
                if report.get("ik_passed") is False:
                    self.error(
                        ValueError(
                            f"IK blocked: {report['max_palm_mm']:.1f} mm, {report['max_palm_deg']:.1f} deg, speed {report['arm_velocity_ratio']:.2f}x"
                        )
                    )
                    return False
                self.outcome = "IK preview finished"
                if report["mode"] == "run":
                    self.outcome = (
                        "Task passed"
                        if report.get("skill_passed")
                        else "Failed: " + report.get("reason", "controller error")
                    )
                    self.status.tooltip = self.outcome
                    if report.get("executed_frames", 0) < 2:
                        self.error(RuntimeError(self.outcome))
                        return False
            self.recorded_scene = self.scene
            self.recording = Path(self.temp.name) / "measured.usdc"
            self.toggle()
        if not self.playing:
            return False
        self.elapsed = monotonic() - self.start
        if isinstance(self.movie, SkillClip):
            phase, done = self.movie.apply(
                self.stage, self.edits, self.rig, self.elapsed
            )
            self.status.text = f"{self.movie.kind}  /  {phase}"
            if done:
                self.close()
                self.status.text = self.outcome or "Preview finished"
            return True
        world, box, done = self.movie.read(self.elapsed)
        self.rig.q = self.rig.angles(world)
        self.rig.draw(self.stage, self.edits, world)
        with Usd.EditContext(self.stage, self.edits):
            set_pose(self.stage.GetPrimAtPath("/World/Objects/carton"), box)
        if done:
            self.close()
            self.status.text = self.outcome or "Replay finished"
        return True
