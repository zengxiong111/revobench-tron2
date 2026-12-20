"""Compose a RevoBench scene or run the full TRON2 lift_carton experiment."""

import argparse
import json
import os
import sys
from pathlib import Path


def physics_app():
    """Run the GUI's background physics process without creating a second renderer."""
    from isaacsim.simulation_app import AppFramework

    root = Path(os.environ["CARB_APP_PATH"]).parent
    flags = [
        "--no-window",
        "--/app/fastShutdown=true",
        "--/plugins/carb.tasking.plugin/threadCount=4",
    ]
    for folder in ("exts", "extscache", "kit/exts"):
        flags.extend(["--ext-folder", str(root / folder)])
    for extension in ("omni.physx", "omni.physics.tensors", "omni.physx.tensors"):
        flags.extend(["--enable", extension])
    app = AppFramework(argv=flags)
    app.update()
    return app


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("revobench", type=Path)
    parser.add_argument("description", type=Path)
    parser.add_argument("--task", default="lift_carton")
    parser.add_argument(
        "--mode", choices=["preview", "smoke", "run", "gui"], default="preview"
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
    parser.add_argument(
        "--replay", type=Path, help="Measured lift_carton USD for the GUI Replay button"
    )
    parser.add_argument(
        "--check-gui",
        action="store_true",
        help="Exercise GUI controls, tactile readings, cameras and scene switching, then exit",
    )
    parser.add_argument(
        "--physics-only",
        action="store_true",
        help="Start minimal Isaac Sim PhysX extensions for run or smoke",
    )
    args = parser.parse_args()
    if args.physics_only and args.mode not in ("run", "smoke"):
        parser.error("--physics-only requires --mode run or smoke")
    if args.check_gui and (args.mode != "gui" or args.task != "lift_carton"):
        parser.error("--check-gui requires --mode gui --task lift_carton")
    args.revobench = args.revobench.resolve()
    if args.replay:
        args.replay = args.replay.resolve()
        if args.mode != "gui" or not args.replay.is_file():
            parser.error("--replay requires --mode gui and an existing transfer USD")
    args.description = args.description.resolve()
    if args.xml:
        args.xml = args.xml.resolve()
    if args.output:
        args.output = args.output.resolve()
    src = args.revobench.resolve() / "src/revobench"
    tasks = {p.stem: p for p in (src / "scenes").glob("*.usda")}
    if args.task not in tasks:
        parser.error(f"Available scenes: {sorted(tasks)}")
    if args.mode in ("run", "smoke") and (not args.xml or args.task != "lift_carton"):
        parser.error("Dynamics requires --task lift_carton and --xml")
    if args.mode == "preview" and not args.output:
        parser.error("Preview requires --output scene.usdc")
    if args.output and (
        args.output.exists() or args.output.suffix not in (".usd", ".usdc")
    ):
        parser.error("Choose a new .usd or .usdc path outside the repositories")
    if args.mode == "gui":
        if not os.environ.get("DISPLAY"):
            parser.error("Run the GUI from an Ubuntu desktop terminal")
        if args.output:
            parser.error("Use --mode run for USD export")
        env = os.environ.copy()
        sys.path.insert(0, str(src.parent))
        # Preserve the original Python search path for an isolated controller run.
        env["PYTHONPATH"] = os.pathsep.join(
            [str(Path(__file__).parent), env.get("PYTHONPATH", "")]
        )
    app = None
    if args.mode != "preview":
        from isaacsim import SimulationApp

        app = (
            physics_app()
            if args.physics_only
            else SimulationApp(
                {
                    "headless": args.mode != "gui",
                    "limit_cpu_threads": 4,
                    "disable_viewport_updates": args.mode != "gui",
                    "multi_gpu": False,
                    "extra_args": [
                        "--/exts/omni.kit.renderer.core/present/enabled=true",
                        "--/app/viewport/grid/enabled=false",
                        "--/app/runLoops/main/rateLimitEnabled=true",
                        "--/app/runLoops/main/rateLimitFrequency=30",
                    ]
                    if args.mode == "gui"
                    else [],
                }
            )
        )
    try:
        if args.mode == "gui":
            from tron2_gui import run

            probe = None
            if args.check_gui:
                from check_gui import GuiCheck

                probe = GuiCheck()
            run(app, args, src, tasks, env, probe)
            if probe and not probe.passed:
                raise RuntimeError("GUI closed before checks completed")
            app.close()
            return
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
