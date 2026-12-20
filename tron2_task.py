"""Binding of the tabletop RevoBench scene to TRON2 motor feedback."""

from contextlib import contextmanager

import numpy as np
from pxr import Gf, Usd, UsdUtils
from scipy.spatial.transform import Rotation
from tron2_sim import NAMES

from check_carton_ik import (
    arm_model,
    carton_path,
    read_touch,
    solve,
    table_height,
    transform,
)
from revobench_plant import RevoBenchPlant, finger_names
from tron2_controller import connect, order_arms
from tron2_usd import ROBOT, Assembly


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


@contextmanager
def attached(stage, xml, q, *, carton=True):
    import omni.physx
    from omni.physics import tensors

    sim = omni.physx.get_physx_simulation_interface()
    if sim.get_attached_stage():
        raise RuntimeError("A PhysX stage is already running")
    sid = UsdUtils.StageCache.Get().Insert(stage)
    try:
        sim.attach_stage(sid.ToLongInt())
        sim.simulate(0.001, 0)
        sim.fetch_results()
        tensor = tensors.create_simulation_view("numpy", sid.ToLongInt())
        view = tensor.create_articulation_view(ROBOT + "/root_joint")
        plant = RevoBenchPlant(view, sim, xml)
        initial = np.array(
            [[q[n] for n in view.shared_metatype.dof_names]], dtype=np.float32
        )
        view.set_dof_positions(initial, plant.instance)
        view.set_dof_velocities(np.zeros_like(initial), plant.instance)
        view.set_dof_position_targets(initial, plant.instance)
        if not carton:
            yield plant, tensor
            return
        box = tensor.create_rigid_body_view("/carton")
        print(
            "PHYSX_READY",
            view.get_dof_positions().shape,
            box.get_transforms(),
            flush=True,
        )
        tips = [
            f"{ROBOT}/{side}_{finger}_DIP_Link"
            for side in ("left", "right")
            for finger in ("thumb", "index", "middle", "ring", "little")
        ]
        contacts = tensor.create_rigid_contact_view(tips, [["/carton"]] * len(tips))
        yield plant, box, contacts
    finally:
        if sim.get_attached_stage() == sid.ToLongInt():
            sim.detach_stage()
        UsdUtils.StageCache.Get().Erase(sid)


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
    if args.mode == "preview":
        base = transform(
            [0, args.base_y, table_height(models) + 0.45],
            Rotation.from_euler("z", 90, degrees=True),
        )
        path = None
    else:
        path, base = grasp_path(args.description, src, args.base_y)
    assembly = Assembly(args.description, base)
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
        with attached(stage, args.xml, q) as (plant, box, contacts):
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
                with connect(plant, args.state_port, args.control_port) as controller:
                    result.update(
                        controller.track(
                            NAMES[:14], path, on_frame=sample, preposition=False
                        )
                    )
                sample()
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
