"""Compose a RevoBench scene or retarget its skills to TRON2."""

import argparse
import json
import os
import sys
from copy import copy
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


def _execute(args, src, tasks):
    if args.task != "lift_carton" and args.mode in ("run", "skill"):
        from revobench_tron2.skills.runner import check_all, execute_skill

        if args.task == "all":
            return check_all(args, src, tasks)
        return execute_skill(args, src)
    from revobench_tron2.skills.carton import execute

    return execute(args, src, tasks[args.task])


def _failed(result):
    return "controller_error" in result or any(
        result.get(k) is False for k in ("transfer_passed", "ik_passed", "skill_passed")
    )


def run_episodes(args, src, tasks, names):
    """Build each scene anew. Only the upstream Arm VM persists across runs."""
    from tron2_sim import ControllerFault, ControlRejected

    from revobench_tron2.control.controller import vm_pool

    passed = faults = incomplete = 0
    with vm_pool(args.vm_runtime) as pool:
        for i, name in enumerate(names, 1):
            options = copy(args)
            options.pool = pool
            options.task = name
            if args.output_dir:
                options.output = args.output_dir / f"{i:03d}-{name}.usdc"
            for attempt in (1, 2):
                try:
                    result = _execute(options, src, tasks)
                    break
                except (
                    ControllerFault,
                    ControlRejected,
                    ConnectionError,
                    TimeoutError,
                ) as exc:
                    faults += 1
                    error = {"kind": type(exc).__name__, "message": str(exc)}
                    print(
                        "\nCONTROLLER_FAULT",
                        json.dumps(
                            dict(task=name, episode=i, attempt=attempt, **error)
                        ),
                        flush=True,
                    )
                    if pool is None or attempt == 2 or isinstance(exc, ControlRejected):
                        result = {
                            "task": name,
                            "mode": "run",
                            "controller_error": error,
                        }
                        incomplete += 1
                        break
            result["controller_attempts"] = attempt
            result["status"] = (
                "controller_error"
                if "controller_error" in result
                else "task_failed"
                if _failed(result)
                else "passed"
            )
            if getattr(options, "embedded", False):
                result["embedded"] = True
            result["episode"] = i
            result["servo_clock"] = "sim"
            if pool is not None:
                result["vm_boots"] = pool.boots
            if args.pool_guest or pool is not None:
                result["vm_mode"] = "managed" if pool is not None else "external_pool"
            passed += int(not _failed(result))
            print("\nSCENE_RESULT", json.dumps(result, allow_nan=False), flush=True)
    if len(names) > 1:
        print(
            "BATCH_RESULT",
            json.dumps(
                {
                    "total": len(names),
                    "passed": passed,
                    "controller_faults": faults,
                    "incomplete": incomplete,
                    "vm_boots": pool.boots if pool is not None else None,
                }
            ),
            flush=True,
        )
    return passed != len(names)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("revobench", type=Path)
    parser.add_argument("description", type=Path)
    parser.add_argument(
        "--task",
        action="append",
        help="Scene name (default lift_carton). Repeat with a pooled VM, or use all.",
    )
    parser.add_argument(
        "--mode", choices=["preview", "smoke", "run", "gui", "skill"], default="preview"
    )
    parser.add_argument(
        "--xml", type=Path, help="DACH_TRON2A robot.xml from tron2-mani-sim"
    )
    parser.add_argument(
        "--output",
        type=Path,
        help="New USD scene overlay or task-specific GUI clip",
    )
    parser.add_argument(
        "--arm-mode",
        choices=("servop", "servoj"),
        default="servop",
        help="Live VM control only. ServoP streams Cartesian poses, ServoJ replays joint plans.",
    )
    parser.add_argument(
        "--embedded",
        action="store_true",
        help="Host-owned PhysX stepping with --vm-runtime",
    )
    vm = parser.add_mutually_exclusive_group()
    vm.add_argument(
        "--vm-runtime",
        type=Path,
        help="Run with an automatic VMPool from the prepared tron2-mani-sim/runtime directory",
    )
    vm.add_argument(
        "--pool-guest",
        action="store_true",
        help="Connect to a running HIL_POOL=1 guest (run or gui)",
    )
    parser.add_argument(
        "--repeat",
        type=int,
        default=1,
        help="Run the task list this many times with a pooled VM",
    )
    parser.add_argument(
        "--output-dir", type=Path, help="New directory for numbered live replays"
    )
    parser.add_argument("--state-port", type=int)
    parser.add_argument("--control-port", type=int)
    parser.add_argument(
        "--base-y",
        type=float,
        default=-0.08,
        help="Manual or carton mount in metres. Other skills use calibrated XY and yaw.",
    )
    parser.add_argument(
        "--replay",
        type=Path,
        help="Matching task USD recording for the GUI Replay button",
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
    parser.add_argument("--text", default="Revo", help="type_text input")
    parser.add_argument(
        "--faces",
        type=int,
        nargs=2,
        choices=range(1, 7),
        default=(2, 5),
        help="Left and right upper die faces",
    )
    args = parser.parse_args()
    names = args.task or ["lift_carton"]
    args.task = names[0]
    if args.embedded and not args.vm_runtime:
        parser.error("--embedded requires --vm-runtime")
    if args.vm_runtime:
        if (
            args.mode != "run"
            or args.state_port is not None
            or args.control_port is not None
        ):
            parser.error("--vm-runtime requires --mode run and assigns its own ports")
        args.vm_runtime = args.vm_runtime.resolve()
        if not (args.vm_runtime / "run_vm.sh").is_file():
            parser.error("--vm-runtime expects tron2-mani-sim/runtime")
        if args.xml is None:
            args.xml = args.vm_runtime / "build/model/xml/robot.xml"
    if args.pool_guest and (args.mode not in ("run", "gui") or not args.xml):
        parser.error("--pool-guest requires run or gui with --xml")
    if args.pool_guest or args.vm_runtime:
        from revobench_tron2.control.controller import require_pool_api

        try:
            require_pool_api()
        except RuntimeError as exc:
            parser.error(str(exc))
    if args.repeat < 1:
        parser.error("--repeat must be positive")
    if (
        len(names) > 1
        or args.repeat != 1
        or (args.task == "all" and args.mode == "run")
    ):
        if args.mode != "run" or not (args.vm_runtime or args.pool_guest):
            parser.error("Multiple runs require --vm-runtime or --pool-guest")
        if args.output:
            parser.error("For multiple runs use --output-dir")
    if args.state_port is None:
        args.state_port = 28477
    if args.control_port is None:
        args.control_port = 28479
    if args.output_dir and (args.mode != "run" or args.output):
        parser.error("--output-dir requires run without --output")
    if args.physics_only and args.mode not in ("run", "smoke", "skill"):
        parser.error("--physics-only requires --mode run, smoke or skill")
    if args.check_gui and (args.mode != "gui" or args.task != "lift_carton"):
        parser.error("--check-gui requires --mode gui --task lift_carton")
    args.revobench = args.revobench.resolve()
    if args.replay:
        args.replay = args.replay.resolve()
        if args.mode != "gui" or not args.replay.is_file():
            parser.error("--replay requires --mode gui and an existing recording")
    args.description = args.description.resolve()
    if args.xml:
        args.xml = args.xml.resolve()
    if args.output:
        args.output = args.output.resolve()
    src = args.revobench.resolve() / "src/revobench"
    tasks = {p.stem: p for p in (src / "scenes").glob("*.usda")}
    batch = args.task == "all" and args.mode == "skill"
    if batch and args.output:
        parser.error("Choose a single task for --output")
    if not args.text.strip():
        parser.error("--text needs at least one visible character")
    if args.mode == "run" and names == ["all"]:
        if len(tasks) != 32 or "lift_carton" not in tasks:
            parser.error("Live --task all requires the pinned 32 RevoBench scenes")
        names = sorted(tasks)
    if not batch and (not names or any(n not in tasks for n in names)):
        parser.error(f"Available scenes: {sorted(tasks)}")
    if args.mode == "skill" and args.task == "lift_carton":
        parser.error("Use --mode run for lift_carton")
    if args.mode in ("run", "smoke") and (
        not args.xml or (args.mode == "smoke" and args.task != "lift_carton")
    ):
        parser.error("Dynamics requires --xml. Smoke requires lift_carton.")
    if args.mode == "preview" and not args.output:
        parser.error("Preview requires --output scene.usdc")
    if args.output and (
        args.output.exists() or args.output.suffix not in (".usd", ".usdc")
    ):
        parser.error("Choose a new .usd or .usdc path outside the repositories")
    if args.xml and args.mode in ("run", "gui", "smoke"):
        from revobench_tron2.control.plant import dach_motor_limits

        try:
            dach_motor_limits(args.xml)
        except (OSError, ValueError) as exc:
            parser.error(str(exc))
    if args.output_dir:
        args.output_dir = args.output_dir.resolve()
        if args.output_dir.exists():
            parser.error("--output-dir must be a new directory")
        args.output_dir.mkdir(parents=True)
    if args.mode == "gui":
        if not os.environ.get("DISPLAY"):
            parser.error("Run the GUI from an Ubuntu desktop terminal")
        if args.output:
            parser.error("Use --mode run or skill for USD export")
        env = os.environ.copy()
        sys.path.insert(0, str(src.parent))
        # Preserve the original Python search path for an isolated controller run.
        env["PYTHONPATH"] = os.pathsep.join(
            [str(Path(__file__).resolve().parents[1]), env.get("PYTHONPATH", "")]
        )
    app = None
    if args.mode != "preview":
        from isaacsim import SimulationApp

        app = (
            physics_app()
            if args.physics_only or args.mode == "skill"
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
            from revobench_tron2.gui.viewer import run

            probe = None
            if args.check_gui:
                from revobench_tron2.gui.check import GuiCheck

                probe = GuiCheck()
            run(app, args, src, tasks, env, probe)
            if probe and not probe.passed:
                raise RuntimeError("GUI closed before checks completed")
            app.close()
            return
        if args.mode in ("run", "skill"):
            sys.path.insert(0, str(src.parent))
        if args.mode == "run":
            failed = run_episodes(args, src, tasks, names * args.repeat)
        else:
            result = _execute(args, src, tasks)
            print("\nSCENE_RESULT", json.dumps(result, allow_nan=False), flush=True)
            failed = _failed(result)
    except Exception:
        if app:
            # Kit's fast shutdown exits the process, so report the error first.
            import traceback

            traceback.print_exc()
            app.app.post_quit(1)
            app.close()
        raise
    if app:
        if failed:
            app.app.post_quit(1)
        app.close()
    if failed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
