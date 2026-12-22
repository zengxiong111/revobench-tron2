"""Play the retargeted lift_carton arm arc on a tron2-mani-sim motor plant."""

import argparse
import json
from pathlib import Path

from tron2_sim.backends import create_plant
from tron2_sim.protocol import CONTROL_PORT, PORT

from revobench_tron2.control.controller import (
    connect,
    order_arms,
    require_pool_api,
    vm_pool,
)
from revobench_tron2.control.plant import dach_motor_limits


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("revobench", type=Path)
    parser.add_argument("description", type=Path)
    parser.add_argument(
        "xml", type=Path, help="Prepared DACH_TRON2A model/xml/robot.xml"
    )
    parser.add_argument("--backend", choices=("isaac", "mujoco"), default="isaac")
    parser.add_argument("--state-port", type=int)
    parser.add_argument("--control-port", type=int)
    parser.add_argument("--base-y", type=float, default=-0.08)
    parser.add_argument(
        "--vm-runtime", type=Path, help="Prepared runtime for an automatic VMPool"
    )
    parser.add_argument(
        "--servo-start",
        action="store_true",
        help="Use a simulation-time ServoJ ramp instead of MoveJ for prepositioning",
    )
    args = parser.parse_args()
    if args.vm_runtime and (
        args.state_port is not None or args.control_port is not None
    ):
        parser.error("--vm-runtime assigns its own ports")
    try:
        dach_motor_limits(args.xml)
        if args.servo_start or args.vm_runtime:
            require_pool_api()
    except (RuntimeError, OSError, ValueError) as exc:
        parser.error(str(exc))
    if args.backend == "isaac":
        from isaacsim import SimulationApp

        # Leave CPU capacity for the controller VM during this single-robot test.
        SimulationApp.DEFAULT_LAUNCHER_CONFIG["limit_cpu_threads"] = 4
    # Isaac Sim registers its own pxr during SimulationApp initialization.
    plant = create_plant(args.backend, args.xml)
    try:
        from revobench_tron2.kinematics import carton_path

        names, path, _ = carton_path(args.revobench, args.description, args.base_y)
        with (
            vm_pool(args.vm_runtime) as pool,
            connect(
                plant,
                args.state_port or PORT,
                args.control_port or CONTROL_PORT,
                pool=pool,
            ) as controller,
        ):
            ramp = controller.move_to_start(
                order_arms(names, path)[0], servo=args.servo_start
            )
            metrics = controller.track(names, path, preposition=False)
            if ramp is not None:
                metrics["start_ramp"] = ramp
            print(
                "TRON2_RESULT",
                json.dumps(
                    {"engine": plant.engine, "version": plant.version, **metrics}
                ),
                flush=True,
            )
    finally:
        plant.close()


if __name__ == "__main__":
    main()
