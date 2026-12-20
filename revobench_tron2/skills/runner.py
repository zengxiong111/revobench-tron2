"""Run a single task or check all non-carton plans in the pinned catalog."""

import json
from copy import copy

from revobench_tron2.kinematics import table_height
from revobench_tron2.skills.motion import MOUNTS, plan
from revobench_tron2.skills.reference import (
    ObjectTracks,
    reference,
    rotate_dice,
    save_motion,
)


def execute_skill(args, src):
    scene = src / "scenes" / f"{args.task}.usda"
    tracks = ObjectTracks(scene) if args.output and args.mode == "skill" else None
    model = {} if args.mode == "run" else None
    cartesian = args.mode == "run" and args.arm_mode == "servop"
    ref = reference(
        src,
        args.task,
        args.text,
        tuple(args.faces),
        tracks,
        model,
        initial_only=cartesian,
    )
    robot, names, q, report = plan(
        args.description,
        table_height(src / "models"),
        args.task,
        ref,
        initial_only=cartesian,
    )
    report["mode"] = args.mode
    if args.mode == "run":
        report["arm_mode"] = args.arm_mode
    if not cartesian:
        report["reference_passed"] = True
    if report.get("ik_passed") is False:
        return report
    if args.mode == "skill":
        if tracks:
            if args.task == "double_dice_reorient":
                rotate_dice(tracks.layer)
            save_motion(args.output, tracks, robot, names, q, ref["labels"], report)
    else:
        from revobench_tron2.skills.live import run_skill

        run_skill(args, src, robot, names, q, model, report)
    return report


def check_all(args, src, tasks):
    if set(tasks) != (set(MOUNTS) | {"lift_carton"}):
        raise ValueError("Scene catalog differs from the pinned 32 tasks")
    passed = 0
    for task in sorted(MOUNTS):
        options = copy(args)
        options.task = task
        try:
            item = execute_skill(options, src)
        except (ValueError, RuntimeError, OSError) as exc:
            item = {"task": task, "ik_passed": False, "error": str(exc)}
        passed += int(item["ik_passed"])
        print("\nSKILL_RESULT", json.dumps(item, allow_nan=False), flush=True)
    return {
        "task": "all",
        "total": len(MOUNTS),
        "passed": passed,
        "ik_passed": passed == len(MOUNTS),
    }
