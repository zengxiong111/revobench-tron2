"""Integration check for a visible Isaac Sim window, using the actual Kit render products."""

from time import monotonic

import numpy as np


class GuiCheck:
    def __init__(self, capture=None):
        self.frame = 0
        self.capture = capture
        self.passed = False

    def __call__(
        self, stage, rig, edits, switch, selection, scenes, skills, touch, feeds, reset
    ):
        from revobench_tron2.gui.jog import AXES, FLEX

        self.frame += 1
        i = self.frame
        if i == 12:
            assert len(scenes) == 32
            assert skills.scene == "lift_carton"
            self.rgb = [rgb.get_data().copy() for _, rgb, _ in feeds]
            assert [x.shape[:2] for x in self.rgb] == [
                (480, 640),
                (320, 320),
                (320, 320),
            ]
            assert all(x[..., :3].std() > 1 for x in self.rgb)
            print(
                "RGB",
                [(x.shape, float(x[..., :3].std())) for x in self.rgb],
                flush=True,
            )
            if self.capture:
                self.capture("cameras")
        if i == 15:
            skills.grip()
        if i == 26:
            for old, (_, rgb, _) in zip(self.rgb, feeds):
                assert not np.array_equal(old, rgb.get_data())
            switch("Tactile")
        if i == 31:
            hands = touch.sensor.hands
            for depth, marker, pressure in touch.sensor.read().values():
                assert depth.shape == (5, 240, 320) and marker.shape == (5, 100, 3)
                assert pressure.shape == (451,)
                for values in (depth, marker, pressure):
                    assert np.isfinite(values).all() and np.any(values)

            for hand in hands.values():
                assert (
                    len(hand.pressure.samples) == 519
                    and hand.pressure.samples.max() > 0
                )
                assert len(hand.pressure.counts) == 451
            print(
                "CONTACT",
                [float(h.pressure.samples.max()) for h in hands.values()],
                flush=True,
            )
            if self.capture:
                self.capture("tactile")
        if i == 34:
            reset()
        if i == 36:
            assert all(
                h.pressure.samples.max() == 0 for h in touch.sensor.hands.values()
            )
            for side in ("left", "right"):
                for key in (*AXES, *FLEX):
                    apply = rig.begin_drag(stage, edits, side, key)
                    assert apply(2) and rig.q != rig.home, (side, key)
                    assert not apply(5000)
                    reset()
            print("JOG 22/22", flush=True)
        if 37 <= i <= 36 + len(scenes):
            assert skills.scene == scenes[(i - 36) % len(scenes)].stem
            assert not stage.GetPrimAtPath("/World/Robot").IsActive()
            assert len(touch.targets) > 0 and touch.bound, (
                skills.scene,
                touch.bound,
                list(touch.targets),
            )
            print("SCENE", skills.scene, flush=True)
        if 36 <= i < 36 + len(scenes):
            switch("Tactile")
            selection.set_value((i - 35) % len(scenes))
        end = 36 + len(scenes)
        if i == end:
            switch("Cameras")
        if i == end + 10 and skills.recording:
            skills.toggle()
            assert skills.playing
            skills.start = monotonic() - 5.2
        if i == end + 12 and skills.recording:
            skills.toggle()
            assert not skills.playing
            assert (
                stage.GetPrimAtPath("/World/Objects/carton")
                .GetAttribute("xformOp:translate")
                .Get()[2]
                > 0.90
            )
            reset()
        if i == end + 15:
            selection.set_value(
                next(
                    j for j, s in enumerate(scenes) if s.stem == "double_dice_reorient"
                )
            )
        if i == end + 16:
            assert skills.run.enabled and skills.scene == "double_dice_reorient"
            if skills.args.pool_guest:
                assert skills.pose.enabled
                skills.first_action()
            else:
                skills.launch()
            self.deadline = monotonic() + 120
        if i > end + 16:
            if skills.child:
                assert monotonic() < self.deadline, "Dice skill timed out"
                return False
            assert skills.playing, skills.status.text
            if skills.args.pool_guest:
                assert skills.movie.kind == "VM feedback"
                assert skills.outcome == "Task passed", skills.outcome
                print("VM_PLAYBACK", skills.outcome, flush=True)
            phase, done = skills.movie.apply(stage, edits, rig, 2.0)
            assert phase and not done and rig.q != rig.home
            assert np.isclose(rig.robot.base[2, 3], rig.default_base[2, 3])
            reset()
            assert np.allclose(rig.robot.base, rig.default_base)
            self.passed = True
            print("GUI_CHECK passed", flush=True)
            return True
        return False
