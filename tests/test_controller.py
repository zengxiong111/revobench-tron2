"""Controller routing tests. These tests have no network or simulator dependency."""

import unittest
from io import StringIO
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from tron2_sim import NAMES

from revobench_tron2.control.controller import order_arms, split_action
from revobench_tron2.control.plant import RevoBenchPlant, finger_names


class ControllerMappingTest(unittest.TestCase):
    def test_arm_order_and_separate_hands(self):
        action = np.arange(56).reshape(2, 28)
        arms, hands = split_action(action)
        np.testing.assert_array_equal(arms, np.r_[0:7, 28:35])
        np.testing.assert_array_equal(hands, action[:, 7:])
        self.assertEqual(NAMES[3], "elbow_L_Joint")
        self.assertEqual(NAMES[10], "elbow_R_Joint")
        self.assertEqual(NAMES[-2:], ("head_pitch_Joint", "head_yaw_Joint"))

    def test_full_articulation(self):
        fingers = [n for side in ("left", "right") for n in finger_names(side)]
        names = list(reversed(fingers + list(NAMES)))
        view, sim = Mock(), Mock()
        view.shared_metatype = SimpleNamespace(dof_names=names)
        view.get_dof_positions.return_value = np.arange(58, dtype=float)[None, :]
        view.get_dof_velocities.return_value = np.zeros((1, 58))
        view.get_dof_limits.return_value = np.tile([-1.0, 1.0], (1, 58, 1))
        for prop in ("stiffnesses", "dampings", "position_targets", "actuation_forces"):
            getattr(view, "get_dof_" + prop).return_value = np.ones((1, 58))
        motors = "".join(f'<motor joint="{n}" ctrlrange="-20 20"/>' for n in NAMES)
        plant = RevoBenchPlant(
            view,
            sim,
            StringIO(
                f"<mujoco><worldbody><body><joint type='free' stiffness='1e09'/></body></worldbody><actuator>{motors}</actuator></mujoco>"
            ),
        )
        np.testing.assert_array_equal(plant.state().positions, np.arange(16)[::-1])
        for setter in (view.set_dof_stiffnesses, view.set_dof_dampings):
            gains = setter.call_args.args[0][0]
            np.testing.assert_array_equal(gains[:16], 0)
            np.testing.assert_array_equal(gains[16:], 1)
        q = np.arange(42).reshape(2, 21) / 50
        plant.set_fingers(q)
        values = view.set_dof_position_targets.call_args.args[0][0]
        np.testing.assert_array_equal(values[:16], 1)
        np.testing.assert_array_equal(values[16:], q.flatten()[::-1])
        with self.assertRaises(ValueError):
            plant.set_fingers(q + 2)
        plant.reset()
        self.assertEqual(plant.time, 0.0)
        plant.step(np.arange(16), np.ones(16))
        with self.assertRaisesRegex(RuntimeError, "fresh"):
            plant.reset()
        forces = view.set_dof_actuation_forces.call_args.args[0][0]
        np.testing.assert_array_equal(forces[:16], np.arange(16, 0, -1))
        np.testing.assert_array_equal(forces[16:], 1)
        sim.simulate.assert_called_once_with(0.001, 0)
        sim.fetch_results.assert_called_once()
        plant.payload = Mock()
        plant.payload.torque.return_value = np.full(14, 5.0)
        view.get_link_transforms.return_value = np.zeros((1, 59, 7))
        plant.step(np.full(16, 18.0), np.zeros(16))
        np.testing.assert_array_equal(
            plant.state().efforts, np.r_[np.full(14, 20.0), 18.0, 18.0]
        )
        np.testing.assert_array_equal(
            view.set_dof_actuation_forces.call_args.args[0][0, 16:], 1
        )

    def test_first_contact_read_uses_the_first_completed_physics_step(self):
        # At t=0 the tensor can still contain impulses from stage attachment.
        view, sim = Mock(), Mock()
        view.shared_metatype.dof_names = list(NAMES) + [
            n for side in ("left", "right") for n in finger_names(side)
        ]
        for field in (
            "positions",
            "velocities",
            "stiffnesses",
            "dampings",
            "actuation_forces",
        ):
            getattr(view, "get_dof_" + field).return_value = np.zeros((1, 58))
        motors = "".join(f'<motor joint="{n}" ctrlrange="-20 20"/>' for n in NAMES)
        observations = []

        def check():
            observations.append((plant.time, sim.fetch_results.call_count))
            if len(observations) == 2:
                raise RuntimeError("Contact limit")

        plant = RevoBenchPlant(
            view,
            sim,
            StringIO(f"<mujoco><actuator>{motors}</actuator></mujoco>"),
            check,
        )
        plant.reset()
        plant.step(np.zeros(16), np.zeros(16))
        self.assertEqual(observations, [])
        plant.step(np.zeros(16), np.zeros(16))
        with self.assertRaisesRegex(RuntimeError, "Contact limit"):
            plant.step(np.zeros(16), np.zeros(16))
        self.assertEqual(observations, [(0.001, 1), (0.002, 2)])
        self.assertEqual(sim.simulate.call_count, 2)

    def test_permuted_names(self):
        path = np.arange(42).reshape(3, 14)
        np.testing.assert_array_equal(order_arms(NAMES[:14][::-1], path[:, ::-1]), path)

    def test_reject_wrong_joints_and_invalid_values(self):
        for names in (NAMES, NAMES[2:], NAMES[:13] + NAMES[:1]):
            with self.assertRaises(ValueError):
                order_arms(names, np.zeros((1, 14)))
        for array in (np.zeros((0, 14)), np.zeros((1, 16)), np.full((1, 14), np.nan)):
            with self.assertRaises(ValueError):
                order_arms(NAMES[:14], array)
        with self.assertRaises(ValueError):
            split_action(np.ones((2, 7)))


if __name__ == "__main__":
    unittest.main()
