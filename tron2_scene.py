"""Compose a RevoBench scene or run the full TRON2 lift_carton experiment."""

import argparse
import json
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("revobench", type=Path)
    parser.add_argument("description", type=Path)
    parser.add_argument("--task", default="lift_carton")
    parser.add_argument(
        "--mode", choices=["preview", "smoke", "run"], default="preview"
    )
    parser.add_argument(
        "--xml", type=Path, help="DACH_TRON2A robot.xml from tron2-mani-sim"
    )
    parser.add_argument(
        "--output",
        type=Path,
        help="Local USD overlay, with measured samples in run mode",
    )
    parser.add_argument("--state-port", type=int, default=28477)
    parser.add_argument("--control-port", type=int, default=28479)
    parser.add_argument("--base-y", type=float, default=-0.08)
    args = parser.parse_args()
    args.description = args.description.resolve()
    if args.xml:
        args.xml = args.xml.resolve()
    if args.output:
        args.output = args.output.resolve()
    src = args.revobench.resolve() / "src/revobench"
    tasks = {p.stem: p for p in (src / "scenes").glob("*.usda")}
    if args.task not in tasks:
        parser.error(f"Available scenes: {sorted(tasks)}")
    if args.mode != "preview" and (not args.xml or args.task != "lift_carton"):
        parser.error("Dynamics requires --task lift_carton and --xml")
    if args.mode == "preview" and not args.output:
        parser.error("Preview requires --output scene.usdc")
    if args.output and (
        args.output.exists() or args.output.suffix not in (".usd", ".usdc")
    ):
        parser.error("Choose a new .usd or .usdc path outside the repositories")
    app = None
    if args.mode != "preview":
        from isaacsim import SimulationApp

        app = SimulationApp(
            {
                "headless": True,
                "limit_cpu_threads": 4,
                "disable_viewport_updates": True,
            }
        )
    try:
        from tron2_task import execute

        result = execute(args, src, tasks[args.task])
        print("SCENE_RESULT", json.dumps(result, allow_nan=False), flush=True)
    except Exception:
        if app:
            # Kit's fast shutdown exits the process, so report the error first.
            import traceback

            traceback.print_exc()
            app.app.post_quit(1)
            app.close()
        raise
    if app:
        if result.get("transfer_passed") is False:
            app.app.post_quit(1)
        app.close()
    if result.get("transfer_passed") is False:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
