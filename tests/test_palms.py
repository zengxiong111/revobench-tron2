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
from revobench_tron2.skills.palms import CupCarry, PalmActions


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
