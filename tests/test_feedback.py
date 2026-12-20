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
from revobench_tron2.control.cartesian import PalmStream, interpolate
from revobench_tron2.control.clearance import SceneGuard, clearance
from revobench_tron2.control.payload import Payload


class FeedbackTests(TestCase):
    def setUp(self):
        self.goal = np.tile(np.eye(4), (2, 1, 1))
        self.stream = PalmStream.__new__(PalmStream)
        self.stream.checks = self.stream.holds = 0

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
