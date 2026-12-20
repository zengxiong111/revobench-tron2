"""Offline palm IK probe for RevoBench 2866d9f and tron2_revo3_description e3b5d03.

Run with Python, NumPy, SciPy and usd-core. No Isaac runtime or mesh files
required. This checks nominal palm targets only, not contact or trajectory safety.
"""

import argparse
import ast
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def transform(xyz, rotation):
    m = np.eye(4)
    m[:3, :3] = rotation.as_matrix()
    m[:3, 3] = xyz
    return m


def vector(node, attr):
    return np.array([float(x) for x in node.attrib[attr].split()])


def origin(joint):
    node = joint.find("origin")
    return transform(
        vector(node, "xyz"), Rotation.from_euler("xyz", vector(node, "rpy"))
    )


def table_height(models):
    stage = Usd.Stage.Open(str(models / "lift_carton_physics.usdc"))
    cache = UsdGeom.XformCache()
    heights = []
    for p in Usd.PrimRange(stage.GetPrimAtPath("/Table")):
        if p.IsA(UsdGeom.Mesh):
            points = np.asarray(UsdGeom.Mesh(p).GetPointsAttr().Get())
            matrix = np.asarray(cache.GetLocalToWorldTransform(p)).T
            heights.append(np.max(points @ matrix[2, :3] + matrix[2, 3]))
    return max(heights)


def read_touch(path):
    # Read the array literal without importing Kit or running the task.
    for stmt in ast.parse(path.read_text()).body:
        if (
            isinstance(stmt, ast.Assign)
            and getattr(stmt.targets[0], "id", "") == "TOUCH"
        ):
            q = np.asarray(ast.literal_eval(stmt.value.args[0]), dtype=float)
            if q.shape == (2, 28):
                return q
    raise ValueError("Expected a 2 x 28 TOUCH constant in carton.py")


def palm_goal(robot, side, q):
    # Reproduce Manipulation.palms from the authored USD home transforms.
    cache = UsdGeom.XformCache()

    def world(name):
        return np.asarray(cache.GetLocalToWorldTransform(robot.GetChild(name))).T

    suffix = side[0].upper()
    sign = 1 if side == "left" else -1
    old = new = np.eye(4)
    for i, angle in enumerate(q[:7], 1):
        joint = robot.GetChild("joints").GetChild(f"Joint{i}_{suffix}")
        home = np.deg2rad(
            joint.GetAttribute("drive:angular:physics:targetPosition").Get()
        )
        link = world(f"Link{i}_{suffix}")
        delta = (angle - home) * (sign if i % 2 else 1)
        new = (
            new
            @ np.linalg.inv(old)
            @ link
            @ transform(0, Rotation.from_euler("z", delta))
        )
        old = link
    return new @ np.linalg.inv(old) @ world(side + "_hand_base_link")


def arm_model(urdf, side, base):
    parents = {j.find("child").get("link"): j for j in urdf.findall("joint")}
    name = side + "_hand_base_link"
    chain = []
    while name != "base_Link":
        j = parents[name]
        axis = None if j.get("type") == "fixed" else vector(j.find("axis"), "xyz")
        chain.append((origin(j), axis, j))
        name = j.find("parent").get("link")
    chain.reverse()
    active = [j for _, axis, j in chain if axis is not None]
    if len(active) != 7:
        raise ValueError("Expected seven arm axes")
    bounds = np.array(
        [[float(j.find("limit").get(k)) for j in active] for k in ("lower", "upper")]
    )

    def fk(q):
        pose = base.copy()
        angles = iter(q)
        for fixed, axis, _ in chain:
            pose = pose @ fixed
            if axis is not None:
                pose = pose @ transform(0, Rotation.from_rotvec(axis * next(angles)))
        return pose

    return fk, bounds, [j.get("name") for j in active]


def solve(fk, bounds, goal, side, previous=None):
    def error(q):
        pose = fk(q)
        delta = Rotation.from_matrix(goal[:3, :3].T @ pose[:3, :3])
        return np.r_[pose[:3, 3] - goal[:3, 3], 0.2 * delta.as_rotvec()]

    if previous is not None:
        # Select a nearby solution for the redundant arm without changing Z.
        fit = least_squares(
            lambda q: np.r_[error(q), 1e-4 * (q - previous)],
            previous,
            bounds=bounds,
            gtol=1e-11,
            max_nfev=60,
        )
        e = error(fit.x)
        return (
            fit.x,
            1000 * np.linalg.norm(e[:3]),
            np.rad2deg(np.linalg.norm(e[3:]) / 0.2),
        )

    sign = 1 if side == "left" else -1
    rng = np.random.default_rng(42)
    seeds = [[-0.5, sign * 0.4, 0, -1.5, 0, 0, 0], *rng.uniform(*bounds, (12, 7))]
    best = None
    for seed in seeds:
        fit = least_squares(error, seed, bounds=bounds, gtol=1e-11, max_nfev=300)
        if best is None or fit.cost < best.cost:
            best = fit
        if best.cost < 1e-14:
            break
    e = error(best.x)
    return best.x, 1000 * np.linalg.norm(e[:3]), np.rad2deg(np.linalg.norm(e[3:]) / 0.2)


def nominal_arc(touch, side):
    # carton.py Carton.hands and Carton.arc, default scene only. The goal
    # moves +0.12 m in X, no yaw. Omit all closed-loop corrections.
    inward = 0.014 if side == "left" else -0.014
    for t in np.arange(301) / 300:
        s = t**3 * (10 + t * (6 * t - 15))
        progress = s**3 * (10 + s * (6 * s - 15))
        pose = touch.copy()
        pose[:3, 3] += [inward + 0.12 * progress, 0.012, 0.54 * s * (1 - s)]
        yield pose


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("revobench", type=Path, help="RevoBench repository root")
    parser.add_argument("description", type=Path, help="tron2_revo3_description root")
    parser.add_argument(
        "--base-y",
        type=float,
        default=-0.08,
        help="Physical base Y in world metres (default -0.08)",
    )
    args = parser.parse_args()
    carton_path(args.revobench, args.description, args.base_y)


def carton_path(revobench, description, base_y=-0.08):
    """Return verified arm names and the 60 Hz dual-arm trajectory in radians."""
    src = revobench / "src/revobench"
    models = src / "models"
    touch = read_touch(src / "carton.py")
    stage = Usd.Stage.Open(str(models / "revotron_physics.usdc"))
    robot = stage.GetPrimAtPath("/revotron_bimanual")
    urdf = ET.parse(description / "assets/assembly.urdf")
    table = table_height(models)
    mount = origin(urdf.find("joint[@name='world_to_base']"))
    # TRON2 faces world +Y. Place the physical base at the bench centerline.
    base = transform(
        [0, base_y, table + 0.45], Rotation.from_euler("z", 90, degrees=True)
    )
    root = base @ np.linalg.inv(mount)
    print(f"table={table:.6f} m, base_Link={base[2, 3]:.6f} m, root={root[2, 3]:.6f} m")
    print(f"Base x=0 m, y={base_y} m, yaw=+90 deg. TOUCH and default nominal arc.")
    fingers = [
        j
        for j in urdf.findall("joint")
        if j.get("type") == "revolute" and j.get("name").startswith(("left_", "right_"))
    ]
    matches = [j for j in fingers if robot.GetChild("joints").GetChild(j.get("name"))]
    zeros = [
        j
        for j in fingers
        if all(float(j.find("limit").get(k)) == 0 for k in ("effort", "velocity"))
    ]
    print(
        f"Hand joint name matches: {len(matches)}/{len(fingers)}."
        f" Zero effort and velocity limits in assembly: {len(zeros)}."
    )
    arm_names, paths = [], []
    passed = True
    for side, source in zip(("left", "right"), touch):
        goal = palm_goal(robot, side, source)
        fk, bounds, names = arm_model(urdf, side, root @ mount)
        q, mm, deg = solve(fk, bounds, goal, side)
        print(side, "goal xyz (m)", goal[:3, 3], f"error {mm:.6f} mm {deg:.6f} deg")
        print(dict(zip(names, q.tolist())))
        passed &= (
            mm < 0.1 and deg < 0.01 and np.all((bounds[0] <= q) & (q <= bounds[1]))
        )
        velocities = np.array(
            [
                float(urdf.find(f"joint[@name='{n}']/limit").get("velocity"))
                for n in names
            ]
        )
        path, errors = [], []
        for target in nominal_arc(goal, side):
            q, mm, deg = solve(fk, bounds, target, side, previous=q)
            path.append(q)
            errors.append((mm, deg))
        arm_names.extend(names)
        paths.append(path)
        peak = np.max(np.abs(np.diff(path, axis=0)) * 60 / velocities)
        mm, deg = np.max(errors, axis=0)
        print(
            f"{side} arc: {len(path)} samples, max errors {mm:.6f} mm, {deg:.6f} deg,"
            f" peak speed {peak:.2%} of URDF limits"
        )
        passed &= (
            mm < 0.1
            and deg < 0.01
            and peak <= 1
            and np.all((bounds[0] <= path) & (path <= bounds[1]))
        )
    if not passed:
        raise ValueError("One or more nominal arm checks failed.")
    return tuple(arm_names), np.hstack(paths), base


if __name__ == "__main__":
    main()
