"""Play the retargeted lift_carton arm arc on a tron2-mani-sim motor plant."""

import argparse
import json
from pathlib import Path

from tron2_sim.backends import create_plant
from tron2_sim.protocol import CONTROL_PORT, PORT

from revobench_tron2.control.controller import connect


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("revobench", type=Path)
    parser.add_argument("description", type=Path)
    parser.add_argument(
        "xml", type=Path, help="Prepared DACH_TRON2A model/xml/robot.xml"
    )
    parser.add_argument("--backend", choices=("isaac", "mujoco"), default="isaac")
    parser.add_argument("--state-port", type=int, default=PORT)
    parser.add_argument("--control-port", type=int, default=CONTROL_PORT)
    parser.add_argument("--base-y", type=float, default=-0.08)
    args = parser.parse_args()
    if args.backend == "isaac":
        from isaacsim import SimulationApp

        # Leave CPU capacity for the controller VM during this single-robot test.
        SimulationApp.DEFAULT_LAUNCHER_CONFIG["limit_cpu_threads"] = 4
    # Isaac Sim registers its own pxr during SimulationApp initialization.
    plant = create_plant(args.backend, args.xml)
    try:
        from revobench_tron2.kinematics import carton_path

        names, path, _ = carton_path(args.revobench, args.description, args.base_y)
        with connect(plant, args.state_port, args.control_port) as controller:
            metrics = controller.track(names, path)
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
