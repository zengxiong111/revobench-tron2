"""Binding of the tabletop RevoBench scene to TRON2 motor feedback."""

import numpy as np
from pxr import Gf, Usd
from scipy.spatial.transform import Rotation
from tron2_sim import NAMES, ControllerFault, ControlRejected

from revobench_tron2.assembly import ROBOT, Assembly
from revobench_tron2.control.cartesian import PalmStream
from revobench_tron2.control.clearance import SceneGuard
from revobench_tron2.control.controller import connect, order_arms
from revobench_tron2.control.payload import Payload
from revobench_tron2.control.plant import attached, finger_names
from revobench_tron2.kinematics import (
    arm_model,
    carton_path,
    nominal_arc,
    palm_goal,
    read_touch,
    solve,
    table_height,
    transform,
)


def poses(src, path):
    fingers = read_touch(src / "carton.py")[:, 7:]
    q = {
        name: value
        for side, row in zip(("left", "right"), fingers)
        for name, value in zip(finger_names(side), row)
    }
    q.update(dict.fromkeys(NAMES, 0.0))
    if path is not None:
        q.update(zip(NAMES[:14], path[0]))
    else:
        for side, sign in (("L", 1), ("R", -1)):
            q[f"proximal_roll_{side}_Joint"] = 0.55 * sign
            q[f"elbow_{side}_Joint"] = -1.35
            q[f"proximal_pitch_{side}_Joint"] = -0.4
        for side in ("left", "right"):
            q.update(dict.fromkeys(finger_names(side), 0.0))
    return q


def grasp_path(description, src, base_y):
    import xml.etree.ElementTree as ET

    names, arc, base = carton_path(src.parents[1], description, base_y)
    arc = order_arms(names, arc)
    robot = ET.parse(description / "assets/assembly.urdf")
    ends = []
    for index in range(2):
        opened = []
        for i, side in enumerate(("left", "right")):
            fk, bounds, _ = arm_model(robot, side, base)
            seed = arc[0 if index == 0 else -1, i * 7 : (i + 1) * 7]
            goal = fk(seed)
            goal[0, 3] += (-1 if i == 0 else 1) * 0.054
            q, mm, deg = solve(fk, bounds, goal, side, previous=seed)
            if mm > 0.1 or deg > 0.01:
                raise ValueError(
                    f"Cannot open {side} hand at endpoint {index}: {mm} mm {deg} deg"
                )
            opened.extend(q)
        ends.append(opened)

    def ramp(a, b):
        s = np.arange(90)[:, None] / 90
        return a + (b - a) * s**3 * (10 - 15 * s + 6 * s**2)

    path = np.vstack(
        [
            ramp(np.array(ends[0]), arc[0]),
            arc,
            ramp(arc[-1], np.array(ends[1])),
            ends[1],
        ]
    )
    for i, name in enumerate(NAMES[:14]):
        limit = robot.find(f"joint[@name='{name}']/limit")
        if not (
            float(limit.get("lower"))
            <= path[:, i].min()
            <= path[:, i].max()
            <= float(limit.get("upper"))
        ) or np.abs(np.diff(path[:, i])).max() * 60 > float(limit.get("velocity")):
            raise ValueError(f"Invalid trajectory for {name}")
    # Observe 120 more samples at the open release pose.
    return np.vstack((path, np.tile(path[-1], (120, 1)))), base


def carton_palms(src):
    """World palm poses for the original approach, lift, release and hold."""
    stage = Usd.Stage.Open(str(src / "models/revotron_physics.usdc"))
    original = stage.GetPrimAtPath("/revotron_bimanual")
    touch = read_touch(src / "carton.py")
    arc = np.stack(
        [
            list(nominal_arc(palm_goal(original, side, row), side))
            for side, row in zip(("left", "right"), touch)
        ],
        axis=1,
    )

    def opened(pose, progress):
        ramp = progress**3 * (10 - 15 * progress + 6 * progress**2)
        poses = np.repeat(pose[None], len(progress), axis=0)
        poses[:, :, 0, 3] += ramp[:, None] * [-0.054, 0.054]
        return poses

    approach = opened(arc[0], 1 - np.arange(90) / 90)
    release = opened(arc[-1], np.arange(91) / 90)
    return np.concatenate(
        (approach, arc, release, np.repeat(release[-1:], 120, axis=0))
    )


def carton_start(assembly, palms):
    # Choose an elbow posture with wrist travel available during the lift.
    from revobench_tron2.skills.motion import Chain, initial_arm

    arms = []
    for side, palm in zip(("left", "right"), palms):
        goal = np.r_[palm[:3, 3], Rotation.from_matrix(palm[:3, :3]).as_quat()]
        q, error = initial_arm(Chain(assembly, side), goal, seed=1)
        mm = np.linalg.norm(error[0, :3]) * 1000
        deg = np.degrees(np.linalg.norm(error[0, 3:]) / 0.2)
        if mm > 0.1 or deg > 0.01:
            raise ValueError(f"Cannot initialize {side} palm: {mm} mm {deg} deg")
        arms.extend(q[0])
    return np.array([arms])


def pre_contact_index(palms):
    # The final 14 mm of commanded inward travel preloads the carton.
    # Check the last open-side sample, before contact resists further motion.
    gap = palms[:91, 1, 0, 3] - palms[:91, 0, 0, 3]
    return int(np.flatnonzero(gap >= gap[-1] + 2 * 0.014)[-1])


def transfer_cartesian(controller, assembly, palms, sample, guard):
    with controller.client.servo_stream() as stream:
        driver = PalmStream(assembly, controller, stream)
        loop = controller.loop
        start = loop.steps
        loop.plant.before_step = guard.check

        def advance():
            driver.send(goal)
            while (loop.steps - start) * loop.plant.dt < (len(driver.errors) + 1) / 60:
                loop.tick()
            driver.observe(goal, requested)

        contact = pre_contact_index(palms)
        result = {"command_hz": 60}
        try:
            for i, requested in enumerate(palms):
                goal = guard.route(requested, driver.measured(), "Transfer")
                advance()
                if i == contact:
                    driver.settle(
                        goal, np.ones(2, dtype=bool), 60, advance, "Carton preload"
                    )
                sample()
        except (ControlRejected, ControllerFault):
            raise
        except RuntimeError as exc:
            result.update(transfer_passed=False, reason=str(exc))
        finally:
            loop.plant.before_step = None
    return {
        **result,
        "frames": len(driver.errors),
        "motor_steps": loop.steps,
        **driver.metrics(),
        **guard.metrics(),
    }


def carton_sensors(plant, tensor):
    box = tensor.create_rigid_body_view("/carton")
    print(
        "PHYSX_READY",
        plant.view.get_dof_positions().shape,
        box.get_transforms(),
        flush=True,
    )
    tips = [
        f"{ROBOT}/{side}_{finger}_DIP_Link"
        for side in ("left", "right")
        for finger in ("thumb", "index", "middle", "ring", "little")
    ]
    contacts = tensor.create_rigid_contact_view(tips, [["/carton"]] * len(tips))
    return box, contacts


def assess(scene, samples):
    """Adapt the three Carton.run checks to a stationary open-arm release."""
    stage = Usd.Stage.Open(str(scene))
    goal = stage.GetPrimAtPath("/World/CartonGoal")
    target = np.asarray(goal.GetAttribute("xformOp:translate").Get())
    inverse = Rotation.from_euler(
        "z", -goal.GetAttribute("xformOp:rotateZ").Get(), degrees=True
    )
    poses = np.array([p for _, _, p, _ in samples], dtype=float)
    forces = np.array([f for _, _, _, f in samples], dtype=float)
    if (
        len(poses) != 602
        or not np.isfinite(poses).all()
        or not np.isfinite(forces).all()
    ):
        raise ValueError("Expected 602 finite pose and force samples")
    lift = slice(91, 391)
    support = int(
        np.count_nonzero((poses[lift, 2] > 0.9025) & (forces[lift].min(axis=1) > 0.3))
    )
    rest = poses[-121]
    rotation = inverse * Rotation.from_quat(rest[3:])
    footprint = np.abs(rotation.as_matrix()[:2, :2]) @ [0.15064, 0.1764]
    error = np.abs(inverse.apply(rest[:3] - target)[:2])
    placed = (
        np.linalg.norm(error) < 0.025
        and np.all(error + footprint <= [0.18, 0.20])
        and rotation.magnitude() < 0.05
        and abs(rest[2] - target[2]) <= 0.01
    )
    drift = np.linalg.norm(poses[-120:, :3] - rest[:3], axis=1).max()
    stable = (
        drift < 0.003
        and np.abs(poses[-120:, 3:] @ rest[3:]).min() >= np.cos(0.02)
        and forces[-120:].max() < 0.05
    )
    return {
        "support_frames": support,
        "placement_error_mm": float(1000 * np.linalg.norm(error)),
        "rotation_error_rad": float(rotation.magnitude()),
        "rest_drift_mm": float(1000 * drift),
        "placed": bool(placed),
        "stable": bool(stable),
        "transfer_passed": bool(support >= 30 and placed and stable),
    }


def execute(args, src, scene):
    models = src / "models"
    cartesian = args.mode == "run" and args.arm_mode == "servop"
    if args.mode == "preview" or cartesian:
        base = transform(
            [0, args.base_y, table_height(models) + 0.45],
            Rotation.from_euler("z", 90, degrees=True),
        )
        path = None
    else:
        path, base = grasp_path(args.description, src, args.base_y)
    assembly = Assembly(args.description, base)
    if cartesian:
        palms = carton_palms(src)
        path = carton_start(assembly, palms[0])
    q = poses(src, path)
    result = {
        "mode": args.mode,
        "task": args.task,
        "joints": len(assembly.joints),
        "base_z": base[2, 3],
    }
    history = []
    if path is not None:
        stage = assembly.physics(models, q, args.xml)
        with attached(stage, args.xml, q) as (plant, tensor):
            if cartesian:
                guard = SceneGuard(stage, plant, tensor, args.task)
                plant.payload = Payload(
                    assembly, list(plant.view.shared_metatype.link_names), args.xml
                )
            box, contacts = carton_sensors(plant, tensor)
            links = list(plant.view.shared_metatype.link_names)

            def sample():
                if len(history) % 60 == 0:
                    print(
                        "CARTON",
                        len(history),
                        plant.time,
                        box.get_transforms()[0, :3],
                        flush=True,
                    )
                force = (
                    np.linalg.norm(contacts.get_contact_force_matrix(plant.dt), axis=-1)
                    .reshape(2, 5)
                    .sum(axis=1)
                )
                history.append(
                    (
                        plant.time,
                        plant.view.get_link_transforms()[0].copy(),
                        box.get_transforms()[0].copy(),
                        force,
                    )
                )

            sample()
            if args.mode == "smoke":
                for _ in range(10):
                    plant.step(np.zeros(16), np.zeros(16))
                sample()
                if not np.isfinite(plant.view.get_dof_positions()).all():
                    raise RuntimeError("Invalid physics state")
            else:
                with connect(
                    plant,
                    args.state_port,
                    args.control_port,
                    pool=getattr(args, "pool", None),
                    embedded=getattr(args, "embedded", False),
                    pool_guest=getattr(args, "pool_guest", False),
                ) as controller:
                    result["arm_mode"] = args.arm_mode
                    if cartesian:
                        result.update(
                            transfer_cartesian(
                                controller, assembly, palms, sample, guard
                            )
                        )
                    else:
                        result.update(
                            controller.track(
                                NAMES[:14], path, on_frame=sample, preposition=False
                            )
                        )
                sample()
                if cartesian:
                    result.update(payload_peak_nm=plant.bias_peak)
                if "reason" not in result:
                    result.update(assess(scene, history[1:-1]))
            result.update(
                carton_max_z=float(max(v[2] for _, _, v, _ in history)),
                carton_final_xyz=history[-1][2][:3].tolist(),
            )
    if args.output:
        overlay = assembly.overlay(scene, q)
        if history:
            overlay.SetTimeCodesPerSecond(60)
            overlay.SetFramesPerSecond(60)
            overlay.SetStartTimeCode(0)
            overlay.SetEndTimeCode(history[-1][0] * 60)
            for t, body_poses, carton, _ in history:
                for name, pose in [*zip(links, body_poses), ("carton", carton)]:
                    dest = (
                        "/World/Objects/carton"
                        if name == "carton"
                        else ROBOT + "/" + name
                    )
                    prim = overlay.GetPrimAtPath(dest)
                    prim.GetAttribute("xformOp:translate").Set(
                        Gf.Vec3d(*pose[:3].tolist()), t * 60
                    )
                    prim.GetAttribute("xformOp:orient").Set(
                        Gf.Quatf(float(pose[6]), *pose[3:6].tolist()), t * 60
                    )
        if not overlay.GetRootLayer().Export(str(args.output.resolve())):
            raise RuntimeError("Cannot export scene")
    return result
