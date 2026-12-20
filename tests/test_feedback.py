"""Regression tests for gravity, contact and Cartesian phase transitions."""

import os
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase, skipUnless
from unittest.mock import Mock

import numpy as np
from scipy.spatial.transform import Rotation
from tron2_sim import NAMES

from revobench_tron2.assembly import Assembly
from revobench_tron2.control.approach import finger_targets
from revobench_tron2.control.cartesian import PalmStream, interpolate
from revobench_tron2.control.clearance import SceneGuard, clearance
from revobench_tron2.control.payload import Payload


class FeedbackTests(TestCase):
    def setUp(self):
        self.goal = np.tile(np.eye(4), (2, 1, 1))
        self.stream = PalmStream.__new__(PalmStream)
        self.stream.checks = self.stream.holds = 0
        self.stream.arrivals = []
        self.stream.policy_errors = []

    def test_hold_until_two_consecutive_samples(self):
        offset = self.goal.copy()
        offset[1, 0, 3] = 0.008
        tilt = self.goal.copy()
        tilt[1, :3, :3] = Rotation.from_euler("z", 4, degrees=True).as_matrix()
        self.stream.measured = Mock(
            side_effect=[offset, self.goal, tilt, self.goal, self.goal]
        )
        hold = Mock()
        self.stream.settle(self.goal, np.array([False, True]), 60, hold, "Grip")
        self.assertEqual(hold.call_count, 4)
        self.assertEqual(self.stream.holds, 4)

    def test_timeout_stops_unreached_grasp(self):
        offset = self.goal.copy()
        offset[0, 1, 3] = 0.015
        self.stream.measured = lambda: offset
        self.assertTrue(self.stream.arrived(self.goal, np.array([False, True])))
        with self.assertRaisesRegex(RuntimeError, "arrival timeout"):
            self.stream.settle(self.goal, np.ones(2, bool), 30, lambda: None, "Grip")
        self.assertEqual(self.stream.holds, 12)

    def test_contact_envelopes_do_not_disable_orientation_check(self):
        goal = self.goal.copy()
        goal[0, 0, 3] = 0.008
        self.stream.measured = lambda: self.goal
        active = np.array([True, False])
        self.assertFalse(self.stream.arrived(goal, active))
        self.assertTrue(self.stream.arrived(goal, active, (10, 4)))
        goal[0, :3, :3] = Rotation.from_euler("z", 5, degrees=True).as_matrix()
        self.assertFalse(self.stream.arrived(goal, active, (10, 4)))

    def test_report_only_the_hand_that_must_arrive(self):
        # Lens swap can have a large left-arm residual when only the right
        # hand is about to close. Report that hand even on a timeout.
        actual = self.goal.copy()
        actual[:, 0, 3] = [0.037, 0.0074]
        self.stream.measured = lambda: actual
        with self.assertRaisesRegex(RuntimeError, "arrival timeout"):
            self.stream.settle(
                self.goal, np.array([False, True]), 60, lambda: None, "Gripping"
            )
        (event,) = self.stream.arrivals
        self.assertFalse(event["passed"])
        self.assertEqual(event["hold_frames"], 24)
        self.assertEqual(list(event["hands"]), ["right"])
        self.assertAlmostEqual(event["hands"]["right"]["mm"], 7.4)

    def test_pickup_adjustment_is_local_and_keeps_policy_poses(self):
        guard = SceneGuard.__new__(SceneGuard)
        guard.task = "lift_kettle_lid"
        guard.hulls = []
        guard.adjustment = 0
        raw = self.goal.copy()
        raw[1, :3, 3] = [0.077, 0.585, 1.140]
        saved = raw.copy()
        result = guard.route(raw, self.goal, "Lowering hand")
        np.testing.assert_array_equal(raw, saved)
        np.testing.assert_array_equal(result[0], raw[0])
        self.assertGreater(guard.adjustment, 0.001)
        self.assertLess(guard.adjustment, 0.020)
        lifted = raw.copy()
        lifted[1, 2, 3] += 0.075
        np.testing.assert_allclose(
            guard.route(lifted, self.goal, "Lifting lid")[1, :3, :3],
            guard.route(raw, self.goal, "Grasping")[1, :3, :3],
        )
        np.testing.assert_array_equal(
            guard.route(raw, self.goal, "Returning home"), raw
        )

    def test_kettle_clearance_does_not_mutate_policy_or_inactive_hand(self):

        q = np.zeros((2, 28))
        q[1, 7] = 1.48
        saved = q.copy()
        output = finger_targets("lift_kettle_lid", q)
        np.testing.assert_array_equal(q, saved)
        np.testing.assert_array_equal(output[0], q[0])
        np.testing.assert_array_equal(output[1, :7], q[1, :7])
        self.assertLess(output[1, 16], 0)
        np.testing.assert_array_equal(finger_targets("cup_hang", q), q)

    def test_desk_reduces_squeeze_only_for_paper(self):
        q = np.zeros((2, 28))
        q[1, 7] = 1.15
        paper = finger_targets("real2sim_desk_tidy", q, "paper_ball_2")
        self.assertGreater(paper[1, 17], 0.3)
        np.testing.assert_array_equal(
            finger_targets("real2sim_desk_tidy", q, "smartphone"), q
        )
        q[1, 7] = 1.4
        q[1, 13:16] = [1.3, 1.3, 0.88]
        paper = finger_targets("real2sim_desk_tidy", q, "paper_ball_2")
        np.testing.assert_allclose(paper[1, 13:16], [0.97, 1.12, 0.78])
        np.testing.assert_array_equal(q[1, 13:16], [1.3, 1.3, 0.88])

    def test_arrival_keeps_unmodified_goal_error(self):
        self.stream.errors = []
        raw = self.goal.copy()
        raw[0, 2, 3] += 0.05
        self.stream.measured = lambda: self.goal
        self.stream.settle(
            self.goal,
            np.array([True, False]),
            60,
            lambda: self.stream.observe(self.goal, raw),
            "Clamp",
        )
        report = self.stream.metrics()["arrivals"][0]
        self.assertTrue(report["passed"])
        self.assertAlmostEqual(report["hands"]["left"]["mm"], 0)
        self.assertAlmostEqual(report["hands"]["left"]["policy_mm"], 50)

    def test_policy_metrics_retain_detours(self):
        self.stream.errors = []
        self.stream.policy_errors = []
        self.stream.measured = lambda: self.goal
        raw = self.goal.copy()
        raw[1, 2, 3] += 0.025
        self.stream.observe(self.goal, raw)
        self.assertAlmostEqual(self.stream.metrics()["policy_peak_mm"], 25.0)
        self.assertAlmostEqual(self.stream.metrics()["palm_peak_mm"], 0.0)

    def test_interpolate_short_rotation(self):
        a, b = self.goal.copy(), self.goal.copy()
        a[1, :3, :3] = Rotation.from_euler("z", 179, degrees=True).as_matrix()
        b[1, :3, :3] = Rotation.from_euler("z", -179, degrees=True).as_matrix()
        b[1, 2, 3] = 0.01
        m = interpolate(a, b, 0.5)
        np.testing.assert_allclose(m[1, :3, :3], np.diag([-1, -1, 1]), atol=1e-10)
        self.assertAlmostEqual(m[1, 2, 3], 0.005)

    def test_local_fixture_clearance(self):
        box = np.array([[-0.1, 0.2, 0], [0.2, 0.4, 0.8225]])
        self.assertAlmostEqual(
            clearance(np.array([[0, 0.3, 0.82], [0, 0.8, 0.7]]), box), 0.0045
        )
        self.assertEqual(clearance(np.array([[0, 0.1, 0.6]]), box), 0)

    def test_sustained_fixture_contact(self):
        guard = SceneGuard.__new__(SceneGuard)
        guard.paths = ["/hand"]
        guard.obstacles = ["/Table"]
        guard.sensor = Mock()
        guard.plant = Mock(dt=0.001)
        guard.peak = guard.contact_time = 0.0
        guard.sensor.get_contact_force_matrix.return_value = np.array([[[0, 0, 10.0]]])
        guard.check()
        guard.sensor.get_contact_force_matrix.return_value *= 0
        guard.check()
        self.assertEqual(guard.contact_time, 0)
        guard.sensor.get_contact_force_matrix.return_value = np.array([[[10.0, 0, 0]]])
        with self.assertRaisesRegex(RuntimeError, "/hand /Table"):
            for _ in range(12):
                guard.check()

    @skipUnless(os.getenv("TRON"), "Set TRON")
    def test_gravity_matches_derivative_of_potential(self):
        robot = Assembly(Path(os.environ["TRON"]), np.eye(4))
        bodies = list(robot.parts)
        with TemporaryDirectory() as d:
            xml = Path(d) / "model.xml"
            xml.write_text(
                "<mujoco>"
                + "".join(
                    f'<body name="wrist_roll_{s}_Link"><body name="grasper_{s}_Link" pos="-0.0317 0 -0.0812"><inertial mass="0.53" pos="-0.00031 0 -0.06329"/></body></body>'
                    for s in "LR"
                )
                + "</mujoco>"
            )
            model = Payload(robot, bodies, xml)
        np.testing.assert_allclose(model.delta, [0.703387, 0.703384], atol=1e-6)

        def poses(q):
            return np.array(list(robot.fk(dict(zip(NAMES, q))).values()))

        def energy(q):
            p = poses(q)[model.ids]
            z = (p[:, :, 2, :3] * model.offsets).sum(axis=2) + p[:, :, 2, 3]
            return (model.mass * z).sum() * 9.81

        q = np.linspace(-0.5, 0.6, 14)
        pose = poses(q)
        links = np.column_stack(
            (pose[:, :3, 3], Rotation.from_matrix(pose[:, :3, :3]).as_quat())
        )
        numerical = [(energy(q + v) - energy(q - v)) / 2e-6 for v in np.eye(14) * 1e-6]
        np.testing.assert_allclose(model.torque(links), numerical, atol=1e-7)
