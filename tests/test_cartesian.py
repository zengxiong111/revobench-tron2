"""TRON2 V2.8.7 Cartesian command and feedback frame checks."""

import os
from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase, skipUnless
from unittest.mock import Mock

import numpy as np
from scipy.spatial.transform import Rotation
from tron2_sim import NAMES

from revobench_tron2.assembly import Assembly
from revobench_tron2.control.cartesian import Cartesian, PalmStream
from revobench_tron2.kinematics import transform
from revobench_tron2.skills.carton import carton_palms, pre_contact_index


@skipUnless(os.getenv("TRON"), "Set TRON")
class CartesianTests(TestCase):
    def setUp(self):
        base = transform([0.13, -0.08, 1.2725], Rotation.from_euler("z", 0.81))
        self.robot = Assembly(Path(os.environ["TRON"]), base)
        self.frames = Cartesian(self.robot)
        # Simultaneous feedback sampled in the V2.8.7 DACH MuJoCo guest.
        q = [
            -0.248497,
            0.098262,
            0,
            -1.099799,
            0,
            -0.000009,
            0.000002,
            -0.248499,
            -0.098263,
            0,
            -1.099798,
            0,
            -0.000009,
            -0.000003,
        ]
        fk = self.robot.fk(dict(zip(NAMES, q)))
        self.wrists = np.stack([fk[name] for name in self.frames.wrists])
        self.palms = self.wrists @ self.frames.wrist_palm

    def test_targets_match_controller_get_ee_pose(self):
        expected = np.array(
            [
                [
                    0.529867,
                    0.232915,
                    -0.394622,
                    0.780828,
                    0.050350,
                    -0.622615,
                    -0.011098,
                ],
                [
                    0.529867,
                    -0.232916,
                    -0.394622,
                    0.780828,
                    -0.050351,
                    -0.622615,
                    0.011099,
                ],
            ]
        )
        targets = self.frames.targets(self.palms)
        np.testing.assert_allclose(targets, expected, atol=0.00005)
        np.testing.assert_allclose(self.robot.base[2, 3], 0.8225 + 0.45)

    def test_hemispheres_and_invalid_input(self):
        target = self.frames.targets(self.palms)
        target[1, 3:] *= -1
        np.testing.assert_allclose(self.frames.targets(self.palms, target), target)
        for invalid in (self.palms[0], self.palms * np.nan):
            with self.assertRaises(ValueError):
                self.frames.targets(invalid)

    def test_runtime_fk_alignment_and_freshness(self):
        driver = PalmStream.__new__(PalmStream)
        driver.frames = self.frames
        driver.control = Mock()
        driver.control.loop.discarded_wall_steps = 5
        driver.runtime = Mock()
        driver.started_ns = 1_000_000_000
        driver.fk_errors = []
        driver.last_fk = 3
        driver.last_observation = None
        driver.previous = self.frames.targets(self.palms)
        fk = driver.previous.copy()
        fk[:, 0] += 0.003
        snapshot = SimpleNamespace(
            fk_seq=3, ee_pose=tuple(fk.ravel()), host_rx_ns=1_010_000_000, fk_age_ms=1
        )
        driver.runtime.snapshot.return_value = snapshot
        driver._observe_fk(self.palms, 1_010_000_000)
        self.assertIsNone(driver._runtime_metrics()["command_fk_rmse_mm"])
        # The sample arrived closer to the previous command and measurement.
        snapshot.fk_seq = 4
        snapshot.host_rx_ns += 3_000_000
        driver.previous = fk
        driver._observe_fk(self.palms, 1_030_000_000)
        driver._observe_fk(self.palms, 1_040_000_000)
        snapshot.fk_seq = 5
        driver._observe_fk(self.palms, 1_080_000_000)
        out = driver._runtime_metrics()
        self.assertEqual(out["fk_samples"], 1)
        self.assertAlmostEqual(out["fk_pair_max_ms"], 2)
        self.assertAlmostEqual(out["command_fk_rmse_mm"], 3)
        self.assertAlmostEqual(out["fk_physx_rmse_mm"], 3)
        self.assertAlmostEqual(out["fk_physx_peak_deg"], 0)
        self.assertEqual(out["discarded_wall_steps"], 5)

    def test_publish_is_distinct_from_tracking(self):
        view = Mock()
        view.shared_metatype.link_names = self.frames.wrists[::-1]
        poses = np.column_stack(
            (
                self.wrists[:, :3, 3],
                Rotation.from_matrix(self.wrists[:, :3, :3]).as_quat(),
            )
        )
        view.get_link_transforms.return_value = poses[None, ::-1]
        control, stream = Mock(), Mock()
        control.loop.runtime = None
        control.loop.plant = SimpleNamespace(view=view)
        control.worker.submit.side_effect = lambda method, *args, **kwargs: method(
            *args, **kwargs
        )
        control._wait.side_effect = lambda result: result
        stream.servo_p.return_value = True
        driver = PalmStream(self.robot, control, stream)
        goals = self.palms.copy()
        goals[0, 0, 3] += 0.012
        driver.send(goals)
        args, kwargs = stream.servo_p.call_args
        self.assertEqual(kwargs, {"target_group": 2})
        np.testing.assert_allclose(args[0], self.frames.targets(goals).ravel())
        driver.observe(goals)
        self.assertAlmostEqual(driver.metrics()["palm_peak_mm"], 12)
        stream.servo_p.return_value = False
        with self.assertRaisesRegex(RuntimeError, "ServoP"):
            driver.send(goals)
        stream.servo_j.assert_not_called()

    @skipUnless(os.getenv("BENCH"), "Set BENCH")
    def test_carton_palm_sequence(self):
        path = carton_palms(Path(os.environ["BENCH"]) / "src/revobench")
        self.assertEqual(path.shape, (602, 2, 4, 4))
        i = pre_contact_index(path)
        self.assertGreaterEqual(path[90, 0, 0, 3] - path[i, 0, 0, 3], 0.014)
        self.assertLess(path[90, 0, 0, 3] - path[i + 1, 0, 0, 3], 0.014)
        np.testing.assert_allclose(
            path[390, :, :3, 3] - path[90, :, :3, 3], [[0.12, 0, 0]] * 2, atol=1e-9
        )
        np.testing.assert_allclose(
            path[90, :, 0, 3] - path[0, :, 0, 3], [0.054, -0.054]
        )
        np.testing.assert_allclose(path[-120:], np.repeat(path[-121:-120], 120, axis=0))


class LiveModeTests(TestCase):
    def test_only_cartesian_vm_bypasses_trajectory_ik(self):
        from unittest.mock import patch

        from revobench_tron2.skills import live, runner

        for mode, arm, direct in (
            ("run", "servop", True),
            ("run", "servoj", False),
            ("skill", "servop", False),
        ):
            args = SimpleNamespace(
                task="hammer",
                mode=mode,
                arm_mode=arm,
                output=None,
                text="Revo",
                faces=(2, 5),
                description=Path("."),
            )
            result = {} if direct else {"ik_passed": False}
            with (
                self.subTest(mode=mode, arm=arm),
                patch.object(runner, "table_height", return_value=0.8225),
                patch.object(runner, "reference") as ref,
                patch.object(
                    runner, "plan", return_value=(None, None, None, result)
                ) as plan,
                patch.object(live, "run_skill") as run,
            ):
                report = runner.execute_skill(args, Path("."))
                self.assertEqual(ref.call_args.kwargs["initial_only"], direct)
                self.assertEqual(plan.call_args.kwargs["initial_only"], direct)
                self.assertEqual(run.called, direct)
                self.assertEqual("ik_passed" in report, not direct)
                self.assertEqual("reference_passed" in report, not direct)

    def test_cartesian_session_follows_policy_beyond_initial_frame(self):
        from contextlib import nullcontext
        from unittest.mock import patch

        from revobench_tron2.skills import live

        q = np.zeros((1, 58))
        robot, plant, control, stream, sim = (Mock() for _ in range(5))
        names = [str(i) for i in range(58)]
        plant.view.shared_metatype.dof_names = names
        plant.view.shared_metatype.link_names = []
        plant.view.get_dof_positions.return_value = q
        plant.dt = 0.001
        control.client.servo_stream.return_value = nullcontext(stream)
        control.loop.steps = 0

        def tick():
            control.loop.steps += 1

        control.loop.tick.side_effect = tick
        sim.clock = 0

        def palms(command):
            values = np.repeat(np.eye(4)[None], 2, axis=0)
            values[:, 0, 3] = command[:, 0]
            return values

        sim.palms.side_effect = palms

        def sequence(sim, *unused):
            for x in (0.1, 0.2, 0.3):
                yield sim.step(np.full((2, 28), x), "Reach")

        args = SimpleNamespace(
            task="hammer",
            arm_mode="servop",
            output=None,
            xml=None,
            state_port=0,
            control_port=0,
            text="",
            faces=(),
        )
        report = {}
        with (
            patch.object(live, "compliant_pads") as pads,
            patch.object(live, "Payload"),
            patch.object(live, "SceneGuard") as guard,
            patch.object(live, "attached", return_value=nullcontext((plant, None))),
            patch.object(live, "connect", return_value=nullcontext(control)),
            patch.object(live, "bind", return_value=sim),
            patch.object(live, "sequence", sequence),
            patch.object(live, "PalmStream") as driver,
        ):
            driver.return_value.metrics.return_value = {}
            guard.return_value.metrics.return_value = {}
            guard.return_value.route.side_effect = lambda p, actual, phase, item: p
            driver.return_value.error.return_value = (np.zeros(2), np.zeros(2))
            live.run_skill(args, Path("."), robot, names, q, {}, report)
        self.assertTrue(report["skill_passed"])
        pads.assert_called_once_with(robot.physics.return_value, robot)
        self.assertEqual(report["executed_frames"], 3)
        self.assertEqual(sim.hand.set_dof_position_targets.call_count, 3)
        self.assertEqual(
            [c.args[0][0, 0, 3] for c in driver.return_value.send.call_args_list],
            [0.1, 0.2, 0.3],
        )
        stream.servo_j.assert_not_called()
