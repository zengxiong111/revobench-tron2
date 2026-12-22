"""Controller ownership and timing at the simulator boundary."""

import json
import os
import sys
from contextlib import nullcontext, redirect_stderr, redirect_stdout
from io import StringIO
from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import MagicMock, Mock, patch

import numpy as np
from tron2_sim import NAMES

from revobench_tron2.cli import main, run_episodes
from revobench_tron2.control.controller import ArmController, connect
from revobench_tron2.control.plant import dach_motor_limits


class SessionTests(TestCase):
    def setUp(self):
        self.plant = Mock(dt=0.001, time=0.0)
        self.plant.state.return_value.positions = np.arange(16, dtype=float)

    def test_pool_keeps_the_leased_loop_and_controller(self):
        client = Mock()
        client.status.return_value = {"firmware": "2.8.7"}
        loop = Mock(plant=self.plant, steps=0)
        pool = Mock()
        pool.acquire.return_value = nullcontext(
            SimpleNamespace(loop=loop, controller=client)
        )
        with connect(self.plant, pool=pool) as arm:
            self.assertIs(arm.loop, loop)
            self.assertIs(arm.client, client)
            loop.tick.assert_not_called()
        pool.acquire.assert_called_once_with(self.plant)

    def test_existing_guest_binds_session_before_advancing(self):
        with (
            patch("revobench_tron2.control.controller.MotorBridge") as bridge,
            patch("revobench_tron2.control.controller.ControllerClient") as client,
        ):
            motor = bridge.return_value.__enter__.return_value
            motor.session = "first"
            motor.exchange.return_value = SimpleNamespace(
                command=SimpleNamespace(positions=np.arange(16)),
                receive_count=18,
                pose_count=1,
            )
            client.return_value.status.return_value = {
                "firmware": "2.8.7",
                "ready": True,
                "servo_ready": True,
            }
            with connect(self.plant, 12010, 12011, pool_guest=True) as arm:
                self.assertEqual(arm.loop.steps, 0)
                client.assert_called_once_with(port=12011, session="first")
                self.plant.step.assert_not_called()
            motor.exchange.return_value.command.positions = np.zeros(16)
            with (
                self.assertRaisesRegex(RuntimeError, "reset pose"),
                connect(self.plant, pool_guest=True),
            ):
                self.fail("bad initial reference accepted")

    def test_bad_firmware_releases_lease(self):
        client = Mock()
        client.status.return_value = {"firmware": "old"}
        pool = Mock()
        lease = pool.acquire.return_value = MagicMock()
        lease.__enter__.return_value = SimpleNamespace(loop=Mock(), controller=client)
        with (
            self.assertRaisesRegex(RuntimeError, "firmware"),
            connect(self.plant, pool=pool),
        ):
            self.fail("bad firmware accepted")
        lease.__exit__.assert_called_once()

    def test_managed_batch_releases_vm_and_preserves_failures(self):
        pool = MagicMock(boots=1)
        pool.__enter__.return_value = pool
        args = SimpleNamespace(
            vm_runtime="runtime", pool_guest=False, output_dir=Path("/tmp")
        )
        with (
            patch(
                "revobench_tron2.control.controller.vm_pool", return_value=pool
            ) as opened,
            patch(
                "revobench_tron2.cli._execute",
                side_effect=[
                    {"skill_passed": False},
                    {"transfer_passed": True},
                    {"skill_passed": True},
                ],
            ) as run,
            redirect_stdout(StringIO()) as output,
        ):
            failed = run_episodes(args, None, {}, ["dice", "lift_carton", "dice"])
        self.assertTrue(failed)
        opened.assert_called_once_with("runtime")
        pool.__exit__.assert_called_once()
        episodes = [call.args[0] for call in run.call_args_list]
        self.assertTrue(all(o.pool is pool for o in episodes))
        self.assertEqual(
            [o.output.name for o in episodes],
            ["001-dice.usdc", "002-lift_carton.usdc", "003-dice.usdc"],
        )
        self.assertEqual(
            json.loads(output.getvalue().split("BATCH_RESULT ")[1]),
            {"total": 3, "passed": 2, "vm_boots": 1},
        )

    def test_invalid_cli_fails_before_kit(self):
        for flags in (
            "--mode run --task dice --task lift_carton",
            "--mode gui --pool-guest",
            "--mode run --repeat 0",
            "--mode run --vm-runtime . --control-port 30000",
            "--mode skill --pool-guest --xml test.xml",
            "--mode run --vm-runtime . --pool-guest",
        ):
            with (
                self.subTest(flags=flags),
                patch("sys.argv", ["test", ".", ".", *flags.split()]),
                redirect_stderr(StringIO()),
                self.assertRaises(SystemExit) as raised,
            ):
                main()
            self.assertEqual(raised.exception.code, 2)

    def test_invalid_or_mobile_xml(self):
        motors = "".join(f'<motor joint="{n}" ctrlrange="-1 1"/>' for n in NAMES)
        for xml in (
            "<bad",
            "<mujoco/>",
            f"<mujoco><actuator>{motors}</actuator></mujoco>".replace("-1 1", "1 1"),
            f'<mujoco><actuator>{motors}<motor joint="wheel"/></actuator></mujoco>',
        ):
            with self.assertRaises(ValueError):
                dach_motor_limits(StringIO(xml))

    def test_servo_start_checks_convergence_before_stream_close(self):
        self.plant.state.return_value.positions = np.zeros(16)
        loop = Mock(plant=self.plant)
        arm = ArmController(loop, Mock(), Mock())
        reference = np.zeros(16)

        def ramp(client, operation, start, target, *, clock, on_tick, **options):
            self.assertEqual((client, operation, clock), (arm.client, "servo_j", "sim"))
            for loop.steps in (5500, 5700, 6000):
                on_tick(SimpleNamespace(command=SimpleNamespace(positions=reference)))
            return {"clock": clock}

        loop.run_servo.side_effect = ramp
        self.assertEqual(arm.move_to_start(np.zeros(14), servo=True)["clock"], "sim")
        loop.tick.assert_not_called()
        reference[7] = 0.003
        with self.assertRaisesRegex(TimeoutError, "reference"):
            arm.move_to_start(np.zeros(14), servo=True)

    def test_live_all_repeats_full_catalog_without_booting_kit(self):
        if "BENCH" not in os.environ:
            self.skipTest("Set BENCH to check the pinned catalog")
        argv = [
            "test",
            os.environ["BENCH"],
            ".",
            "--mode",
            "run",
            "--task",
            "all",
            "--pool-guest",
            "--xml",
            "robot.xml",
            "--repeat",
            "2",
            "--physics-only",
        ]
        with (
            patch("sys.argv", argv),
            patch.dict("sys.modules", {"isaacsim": MagicMock()}),
            patch("revobench_tron2.control.plant.dach_motor_limits"),
            patch("revobench_tron2.cli.physics_app"),
            patch("revobench_tron2.cli.run_episodes", return_value=False) as run,
            patch("sys.path", list(sys.path)),
        ):
            main()
        options, _, tasks, names = run.call_args.args
        self.assertTrue(options.pool_guest)
        self.assertEqual(len(tasks), 32)
        self.assertEqual(names, sorted(tasks) * 2)
        self.assertEqual(names.count("lift_carton"), 2)
