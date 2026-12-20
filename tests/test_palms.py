"""Direct ServoP actions, compliant rubber selection and grasp commands."""

import os
from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase, skipUnless

import numpy as np
from scipy.spatial.transform import Rotation

from revobench_tron2.assembly import Assembly
from revobench_tron2.control.approach import finger_targets
from revobench_tron2.control.plant import fingertip_shapes
from revobench_tron2.skills.palms import (
    BurrActions,
    CupCarry,
    HammerActions,
    HammerStroke,
    PalmActions,
)


class Templates:
    def __init__(self):
        self.home = self.target = np.zeros((2, 28))

    def palms(self, q):
        if np.max(abs(q[:, :7])) > np.pi:
            raise AssertionError("Packed waypoint passed to template FK")
        result = np.tile(np.eye(4), (2, 1, 1))
        result[:, :3, 3] = q[:, :3]
        return result

    def move(self, goal, ticks, label):
        yield goal, ticks, label

    def carry(self, goal, rotation, ticks, label):
        yield goal, rotation, ticks, label

    def shift(self, *args):
        raise AssertionError("Virtual IK requested")


class Direct(PalmActions, Templates):
    pass


class PalmTests(TestCase):
    def test_shift_uses_world_rotation_and_mixed_templates(self):
        sim = Direct()
        template = sim.home.copy()
        template[:, 7:] = 0.4
        delta = [[0.1, 0, 0], [0, 0.02, 0]]
        q = sim.shift(template, delta, [[1, 0, 0], [0, 1, 0]])
        q[1, :7] = [0, 0.3, 0, 0, 0, 0, -1.5]
        result = sim.shift(q, delta, [[0, 0, 1], [0, 0, 0]])
        poses = sim.palms(result)
        np.testing.assert_allclose(poses[:, :3, 3], [[0.2, 0, 0], [0, 0.32, 0]])
        np.testing.assert_allclose(
            poses[0, :3, :3], Rotation.from_euler("xz", [1, 1]).as_matrix(), atol=1e-12
        )
        np.testing.assert_array_equal(template[:, :7], 0)
        np.testing.assert_array_equal(result[:, 7:], template[:, 7:])

    def test_short_arc_and_finger_interpolation(self):
        sim = Direct()
        start = sim.shift(sim.home, np.zeros((2, 3)), [[0, 0, 3.1], [0, 0, 0]])
        sim.target = start
        end = sim.shift(start, [[0, 0, 0.1], [0, 0, 0]], [[0, 0, 0.1], [0, 0, 0]])
        end[0, 8] = 1
        middle, final = list(sim.interpolate(end, 2))
        self.assertAlmostEqual(middle[0, 8], 0.5)
        self.assertLess(abs(final[0, 3:7] - start[0, 3:7]).max(), 0.06)
        np.testing.assert_allclose(
            sim.palms(middle)[0, :3, :3],
            Rotation.from_euler("z", 3.15).as_matrix(),
            atol=1e-12,
        )
        np.testing.assert_allclose(sim.palms(final), sim.palms(end), atol=1e-12)

    def test_hammer_retraces_only_after_physical_strike(self):
        class Tool:
            def check_grip(self):
                self.checked = True

            def place(self, sim, height, ticks, label):
                yield height, ticks, label

        class Hammer(HammerStroke, Tool):
            pass

        task, sim = Hammer(), Templates()
        self.assertEqual(
            list(task.place(sim, 0.12, 120, "Aiming")), [(0.12, 120, "Aiming")]
        )
        self.assertTrue(task.checked)
        sim.target[1, 2] = 1.1
        self.assertEqual(
            list(task.place(sim, -0.026, 48, "Striking")), [(-0.026, 48, "Striking")]
        )
        sim.target[1, 2] = 0.97
        ((end, ticks, label),) = task.place(sim, 0.18, 120, "Retracting")
        self.assertEqual((ticks, label), (120, "Retracting"))
        self.assertAlmostEqual(end[1, 2], 1.1)
        self.assertAlmostEqual(sim.target[1, 2], 0.97)

    def test_hammer_preloads_turn_only_on_loaded_lift(self):
        class Hammer(HammerActions, Templates):
            pass

        sim = Hammer()
        sim.task = SimpleNamespace()
        goal = sim.shift(sim.home, [[0, 0, 0], [0, 0, 0.25]])
        saved = goal.copy()
        ((empty, ticks, _),) = sim.move(goal, 120, "Raising")
        self.assertEqual(ticks, 120)
        np.testing.assert_array_equal(empty, saved)
        ((loaded, _, _),) = sim.move(goal, 300, "Lifting")
        a, b = sim.palms(saved), sim.palms(loaded)
        np.testing.assert_allclose(a[:, :3, 3], b[:, :3, 3])
        np.testing.assert_allclose(a[0], b[0])
        self.assertFalse(np.allclose(a[1, :3, :3], b[1, :3, :3]))
        np.testing.assert_array_equal(goal, saved)

    def test_hammer_turn_uses_measured_face_and_retains_opposition(self):
        class Hammer(HammerActions, Templates):
            pass

        sim = Hammer()
        face = np.array([0.23, 0.52, 1.17])
        normal = np.array([0.8, 0, -0.6])
        nail = np.array([-0.12, 0.47, 1.0])
        sim.task = SimpleNamespace(face=lambda: (face, normal), nail_top=lambda: nail)
        sim.target[1, :3] = [0.33, 0.46, 1.13]
        sim.target[1, 7:] = 0.7
        ((raised, ticks, label),) = sim.translate(
            [[0, 0, 0], [0, 0, 0.15]], 120, "Raising"
        )
        self.assertEqual((ticks, label), (120, "Raising"))
        start = sim.palms(sim.target)
        sim.target = raised
        current = sim.palms(raised)
        np.testing.assert_allclose(
            current[1, :3, 3], [0.33, 0.46, 1.13] + np.array([-0.036, 0, 0.07])
        )
        self.assertFalse(np.allclose(current[1, :3, :3], start[1, :3, :3]))
        ((turned, _, _),) = sim.move(sim.home, 180, "Turning")
        final = sim.palms(turned)
        change = final[1, :3, :3] @ current[1, :3, :3].T
        np.testing.assert_allclose(change @ normal, [0, 0, -1], atol=1e-12)
        predicted = final[1, :3, 3] + change @ (face - current[1, :3, 3])
        np.testing.assert_allclose(predicted[:2], nail[:2], atol=1e-12)
        self.assertGreater(predicted[2], nail[2] + 0.12)
        np.testing.assert_allclose(final[0], start[0])
        np.testing.assert_allclose(turned[1, 7:], 0.7)

    def test_cup_insertion_moves_the_waypoint_and_keeps_the_measured_branch(self):
        class Rack:
            def seat(self, tip, axis):
                yield tip + axis * 0.024 + [0, -0.012, -0.016]
                yield self.capture()

        class Cup(CupCarry, Rack):
            def capture(self):
                return measured.copy()

        measured = np.array([0.002, 0.476, 1.122])
        tip = measured.copy()
        axis = np.array([0.904, 0.0, 0.427])
        goal, captured = Cup().seat(tip, axis)
        np.testing.assert_allclose(
            goal, measured + axis * 0.024 + [0.009, -0.008, -0.028]
        )
        np.testing.assert_array_equal(tip, measured)
        np.testing.assert_array_equal(captured, measured)

    def test_burr_extract_countermoves_the_brace_without_changing_native_delta(self):
        class Recorder(Templates):
            def translate(self, delta, ticks, status):
                yield np.array(delta), ticks, status

        class Burr(BurrActions, Recorder):
            pass

        sim = Burr()
        initial = [[0, 0, 0], [0.114, 0, 0]]
        ((delta, ticks, status),) = sim.translate(initial, 150, "Extract")
        self.assertEqual((ticks, status), (150, "Extract"))
        np.testing.assert_allclose(delta, [[-0.003, 0.001, 0], [0.120, 0.001, 0.002]])
        np.testing.assert_allclose(initial, [[0, 0, 0], [0.114, 0, 0]])
        ((plain, _, _),) = sim.translate(initial, 125, "Carry")
        np.testing.assert_allclose(plain, initial)

    def test_post_pinch_extends_only_the_two_contact_fingers(self):
        class Burr(BurrActions, Templates):
            pass

        sim = Burr()
        sim.task = SimpleNamespace()
        goal = np.full_like(sim.home, 0.3)
        saved = goal.copy()
        ((pinch, ticks, label),) = sim.move(goal, 50, "Pinch")
        self.assertEqual((ticks, label), (50, "Pinch"))
        np.testing.assert_array_equal(goal, saved)
        np.testing.assert_array_equal(pinch[0], saved[0])
        np.testing.assert_array_equal(pinch[1, :7], saved[1, :7])
        np.testing.assert_array_equal(pinch[1, 16:], saved[1, 16:])
        self.assertAlmostEqual(pinch[1, 8] - goal[1, 8], 0.085 * 0.36)
        self.assertAlmostEqual(pinch[1, 14] - goal[1, 14], 0.085 * 0.82)

    def test_burr_corrects_about_post_before_finishing_lift(self):
        class Recorder(Templates):
            def translate(self, delta, ticks, status):
                yield np.array(delta), ticks, status

        class Burr(BurrActions, Recorder):
            pass

        sim = Burr()
        pos = np.array([-0.047, 0.49, 0.893])
        tilt = np.array([0.10, 0.12, 0.15])
        pose = np.r_[pos, Rotation.from_rotvec(tilt).as_quat()]
        sim.task = SimpleNamespace(
            post=0, blocks=SimpleNamespace(get_transforms=lambda: pose[None])
        )
        sim.target[1, :3] = [0.04, 0.41, 1.04]
        first, rest = sim.translate([[0, 0, 0], [0, 0, 0.122]], 162, "Extract post")
        moved = sim.palms(first[0])[1]
        pivot = moved[:3, 3] + moved[:3, :3] @ (pos - sim.target[1, :3])
        np.testing.assert_allclose(pivot, pos + [-0.002, 0.002, 0.013])
        self.assertLess(
            np.linalg.norm(
                (
                    Rotation.from_matrix(moved[:3, :3]) * Rotation.from_rotvec(tilt)
                ).as_rotvec()
            ),
            0.05,
        )
        np.testing.assert_allclose(pivot + rest[0][1], pos + [0.002, -0.002, 0.127])
        np.testing.assert_allclose(rest[0][0], 0)
        np.testing.assert_array_equal(sim.target[:, 7:], 0)

    def test_burr_opens_in_stages_and_preserves_the_left_pinch(self):
        class Burr(BurrActions, Templates):
            pass

        sim = Burr()
        sim.task = SimpleNamespace()
        sim.target = sim.shift(sim.home, [[0, 0, 1], [0.28, 0.37, 0.967]])
        sim.target[:, 7:] = 0.8
        goal = sim.target.copy()
        goal[1, 7:] = 0.3
        saved = goal.copy()
        stages = list(sim.move(goal, 45, "Release key"))
        self.assertEqual(
            [label for _, _, label in stages], ["Align", "Release key", "Release key"]
        )
        for (q, _, _), finger in zip(stages, (0.8, 0.6, 0.3)):
            np.testing.assert_allclose(q[1, 7:], finger)
            np.testing.assert_allclose(q[0], sim.target[0])
        np.testing.assert_allclose(sim.palms(stages[1][0]), sim.palms(stages[2][0]))
        np.testing.assert_array_equal(goal, saved)

    def test_cup_roll_preserves_branch_axis_and_native_steps(self):
        class Cup(CupCarry, Templates):
            pass

        cup = Cup()
        measured = Rotation.from_euler("x", 1.9)
        cup.cup = SimpleNamespace(
            get_transforms=lambda: np.array([[0, 0, 0, *measured.as_quat()]])
        )
        goal = np.array([0.1, 0.4, 1.1])
        requested = Rotation.from_euler("zyx", [1.1, 0.3, 2.1])
        for phase in ("Turning cup", "Aligning", "Seating cup"):
            ((p, rot, ticks, label),) = cup.carry(goal, requested, 120, phase)
            self.assertEqual((ticks, label), (120, phase))
            np.testing.assert_allclose(
                rot.as_matrix()[:, 2], requested.as_matrix()[:, 2], atol=1e-12
            )
            depth = 0.007 if phase == "Seating cup" else 0
            np.testing.assert_allclose(p, goal - [0, 0, depth])
            if phase == "Aligning":
                np.testing.assert_allclose(rot.as_matrix(), requested.as_matrix())

    def test_phone_release_timing_is_item_specific(self):
        sim = Direct()
        for item, expected in (("smartphone", (9, 12)), ("paper_ball_1", (22, 26))):
            sim.task = SimpleNamespace(target=item)
            for label, ticks, duration in zip(("Relax", "Release"), (22, 26), expected):
                ((goal, count, _),) = sim.move(sim.home, ticks, label)
                self.assertEqual(count, duration)
                np.testing.assert_array_equal(goal, sim.home)

    def test_headphones_clear_before_opening_and_stay_clear(self):
        sim = Direct()
        sim.task = SimpleNamespace(target="over_ear_headphones")
        closed = sim.home.copy()
        closed[1, 7:] = 1.0
        ((sim.target, _, _),) = sim.move(closed, 22, "Relax")
        np.testing.assert_array_equal(closed[1, 7:], 1.0)
        self.assertLess(sim.target[1, 8], closed[1, 8])
        release = sim.shift(sim.home, [[0, 0, 0], [0, -0.014, 0.015]])
        original = release.copy()
        (clear, _, _), (opened, _, _) = sim.move(release, 55, "Release")
        np.testing.assert_array_equal(clear[:, 7:], sim.target[:, 7:])
        np.testing.assert_array_equal(opened[:, 7:], release[:, 7:])
        np.testing.assert_allclose(sim.palms(clear), sim.palms(opened))
        self.assertGreater(sim.palms(clear)[1, 0, 3], sim.palms(release)[1, 0, 3])
        sim.target = opened
        ((hold, _, _),) = sim.move(release, 18, "Rest")
        np.testing.assert_array_equal(hold, opened)
        np.testing.assert_array_equal(release, original)

    def test_pipette_roll_preserves_tip_and_idle_hand(self):
        sim = Direct()
        sim.task = SimpleNamespace(target="pipette")
        goal = sim.shift(sim.home, [[-0.1, 0.43, 1.18], [0.23, 0.4, 1.05]])
        ((q, ticks, label),) = sim.move(goal, 170, "Turning")
        self.assertEqual((ticks, label), (170, "Turning"))
        before, after = sim.palms(goal), sim.palms(q)
        tip = [-0.08, 0.55, 1.004, 1]
        np.testing.assert_allclose(
            after[0] @ np.linalg.solve(before[0], tip), tip, atol=1e-12
        )
        np.testing.assert_allclose(after[1], before[1], atol=1e-12)
        np.testing.assert_allclose(
            after[0, :3, :3], Rotation.from_euler("z", 0.55).as_matrix()
        )
        np.testing.assert_array_equal(next(sim.move(goal, 20, "Inserting"))[0], goal)

    def test_grip_is_a_command_only(self):
        q = np.zeros((2, 28))
        q[1, 14] = 0.59
        original = q.copy()
        target = finger_targets("kitchen", q)
        np.testing.assert_array_equal(q, original)
        np.testing.assert_array_equal(target[0], q[0])
        np.testing.assert_array_equal(target[:, :7], q[:, :7])
        np.testing.assert_allclose(target[1, [9, 13, 14]], [0.055, 0.035, 0.65])
        np.testing.assert_array_equal(finger_targets("pen_spin", q), q)

    @skipUnless(os.getenv("TRON"), "Set TRON")
    def test_only_rubber_collision_meshes(self):
        robot = Assembly(Path(os.environ["TRON"]), np.eye(4))
        pads = list(fingertip_shapes(robot))
        self.assertEqual(len(pads), 10)
        self.assertEqual(len({s.split("/")[0] for s in pads}), 10)
        for path in pads:
            body, index = path.split("/collision_")
            self.assertTrue(body.endswith("_DIP_Link"))
            meshes = [
                m for link, _ in robot.parts[body] for m in link.findall("collision")
            ]
            mesh = meshes[int(index)].find("geometry/mesh")
            self.assertIn("rubber", mesh.get("filename").lower())
