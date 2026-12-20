"""Bounded trajectory IK for measured RevoBench palm frames, in world metres."""

import numpy as np
from scipy.linalg import solveh_banded
from scipy.spatial.transform import Rotation
from tron2_sim import NAMES

from revobench_tron2.assembly import mounts
from revobench_tron2.control.approach import STARTS
from revobench_tron2.control.plant import finger_names
from revobench_tron2.kinematics import vector


def limits(robot, names):
    return np.array(
        [
            [float(robot.joints[n][3].find("limit").get(k)) for n in names]
            for k in ("lower", "upper", "velocity")
        ]
    )


class Chain:
    def __init__(self, robot, side):
        self.base = robot.base
        self.sign = 1 if side == "left" else -1
        self.names = NAMES[:7] if side == "left" else NAMES[7:14]
        self.low, self.high, _ = limits(robot, self.names)
        self.chain = []
        parent = "base_Link"
        for n in self.names:
            p, child, fixed, j = robot.joints[n]
            if p != parent:
                raise ValueError(n)
            axis = vector(j.find("axis"), "xyz")
            x, y, z = axis
            k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
            self.chain.append((fixed, axis, k, k @ k))
            parent = child
        body, self.mount = mounts(robot)[side + "_hand_base_link"]
        if body != parent:
            raise ValueError(body)

    def evaluate(self, q, pose):
        xyz = self.base[:3, 3]
        rot = self.base[:3, :3]
        axes = np.empty((len(q), 3, 7))
        points = np.empty_like(axes)
        for i, (fixed, axis, k, k2) in enumerate(self.chain):
            xyz = xyz + rot @ fixed[:3, 3]
            rot = rot @ fixed[:3, :3]
            points[:, :, i] = xyz
            axes[:, :, i] = rot @ axis
            theta = q[:, i, None, None]
            rot = rot @ (np.eye(3) + np.sin(theta) * k + (1 - np.cos(theta)) * k2)
        xyz = xyz + rot @ self.mount[:3, 3]
        rot = rot @ self.mount[:3, :3]
        err = Rotation.from_matrix(pose[1] @ rot.transpose(0, 2, 1)).as_rotvec()
        dp = np.cross(axes, xyz[:, :, None] - points, axis=1)
        return np.column_stack((pose[0] - xyz, 0.2 * err)), np.concatenate(
            (dp, 0.2 * axes), axis=1
        )

    def fit(self, q, goals, iterations, smooth):
        """Use metres and a 0.2 m lever arm for orientation residuals.

        The primary diagonal blocks hold each frame's JᵀJ. A decreasing
        first-difference penalty couples adjacent frames seven columns apart.
        Repeat the solve with outward directions fixed at active joint bounds.
        """
        pose = (goals[:, :3], Rotation.from_quat(goals[:, 3:]).as_matrix())
        n = len(q)
        a = np.zeros((8, n * 7))
        row, col = np.triu_indices(7)
        index = (col - row, row + 7 * np.arange(n)[:, None])
        for i in range(iterations):
            e, j = self.evaluate(q, pose)
            jt = j.transpose(0, 2, 1)
            h = jt @ j
            rhs = (jt @ e[:, :, None])[:, :, 0]
            weight = smooth * (1 - i / iterations) ** 3
            delta = weight * np.diff(q, axis=0)
            rhs[:-1] += delta
            rhs[1:] -= delta
            a[index] = h[:, row, col]
            a[0] += max(1e-6, 0.002 * (1 - i / iterations) ** 3)
            a[0, :-7] += weight
            a[0, 7:] += weight
            a[7, :-7] = -weight
            dq = solveh_banded(a, rhs.ravel(), lower=True).reshape(n, 7)
            stuck = ((q <= self.low + 1e-8) & (dq < 0)) | (
                (q >= self.high - 1e-8) & (dq > 0)
            )
            if stuck.any():
                a[0] += 1e5 * stuck.ravel()
                dq = solveh_banded(a, rhs.ravel(), lower=True).reshape(n, 7)
            q = np.clip(
                q + dq / np.maximum(1, np.max(abs(dq), axis=1, keepdims=True) / 0.3),
                self.low,
                self.high,
            )
        e, _ = self.evaluate(q, pose)
        return q, e

    def solve(self, goals, seed):
        s = self.sign
        start = np.array(SEEDS[seed]) * [1, s, s, 1, s, 1, s]
        q = None
        prev = None
        for stride, iterations, smooth in [
            (48, 56, 0.01),
            (16, 24, 0.001),
            (5, 18, 0.0008),
            (1, 9, 0.0008),
        ]:
            idx = np.unique(np.r_[0 : len(goals) : stride, len(goals) - 1])
            if q is None:
                q = np.tile(start, (len(idx), 1))
            else:
                q = np.stack([np.interp(idx, prev, joint) for joint in q.T], axis=1)
            q, e = self.fit(q, goals[idx], iterations, smooth)
            prev = idx
        return q, e


SEEDS = [
    [-0.6, 0.7, -0.6, -1.55, 0, 0, 0],
    [-1.1, 1.6, -1.7, -1.3, -0.9, 0, 1.2],
    [0.1, 0.4, 0.5, -1.8, 0.6, -0.4, -1.1],
    [-1.0, 0.2, -2, -2, 0, 0, 0],
    [-0.8, 1.8, -2.8, -1.65, -0.1, 0, 0],
]
# Calibrated planar mounts (x, y, yaw offset in radians) and IK seed pair.
MOUNTS = {
    "carry_dutch_oven": (-0.054334, 0.153157, 0.19013, 0, 0),
    "coffee_handle_turn": (0.106191, -0.047516, -0.254674, 0, 0),
    "cube_reorient": (-0.003659, -0.083007, -0.026508, 0, 0),
    "cup_hang": (-0.272635, 0.111169, 0.806892, 0, 0),
    "dj_turntable": (0.141563, -0.174653, -0.363633, 1, 3),
    "double_dice_reorient": (0, -0.2, 0, 1, 1),
    "fasten_screw": (0.043023, -0.07597, -0.127133, 0, 0),
    "fold_glasses": (0.01735, -0.010525, -0.014818, 0, 0),
    "folder_store_pen": (-0.060821, 0.049092, -0.2718, 0, 0),
    "hammer": (0.0552, 0.114299, -0.178874, 0, 0),
    "insert_peg": (-0.014189, -0.152552, 0.279566, 0, 0),
    "insert_pen": (-0.090598, -0.093089, -0.174231, 1, 1),
    "insert_pipette": (-0.130304, -0.118322, -0.009618, 1, 1),
    "install_dimm_power_on": (0.154065, -0.048432, 0.032623, 0, 0),
    "kitchen": (-0.049814, -0.034227, -0.20358, 0, 0),
    "lift_bucket": (0.135274, -0.002453, -0.109158, 0, 0),
    "lift_kettle_lid": (-0.148815, 0.034593, -0.098945, 0, 0),
    "lift_pot_lid": (-0.137231, 0.126151, -0.083389, 0, 0),
    "open_stapler": (-0.127758, -0.048386, -0.181139, 0, 0),
    "pen_spin": (0.0, -0.08, 0.0, 0, 0),
    "plug_charger": (0.030884, -0.164921, 0.1326, 0, 0),
    "power_drill": (0.078709, 0.024484, 0.020737, 0, 0),
    "pull_jenga_block": (-0.038673, 0.087731, -0.008118, 0, 0),
    "real2sim_desk_tidy": (-0.105455, 0.030609, -0.366999, 1, 1),
    "rotate_knob": (-0.125282, 0.112292, -0.19185, 0, 0),
    "solve_burr_puzzle": (0.028734, -0.119338, 0.23414, 0, 0),
    "sop_lab_pipetting": (0.091342, -0.036757, 0.000368, 0, 0),
    "stack_blocks": (0.160276, 0.059714, -0.178119, 0, 0),
    "swap_dslr_lens": (-0.238527, -0.121867, -0.024634, 0, 0),
    "type_text": (-0.086088, -0.209533, 0.163244, 1, 1),
    "wooden_labyrinth": (0.18275, -0.080222, -0.141825, 0, 0),
}


def dice_frame(index):
    # Independent yaw about each in-air grasp preserves the upward face and gravity.
    sign = 1 if index == 0 else -1
    return np.array([-0.25 * sign, 0.34, 1.2]), Rotation.from_euler(
        "z", sign * 30, degrees=True
    )


def initial_arm(chain, goal, seed):
    candidates = []
    for index in dict.fromkeys([seed, *range(len(SEEDS))]):
        arm, e = chain.solve(goal[None], index)
        score = np.linalg.norm(e)
        candidates.append((score, arm, e))
        if score < 1e-5:
            break
    return min(candidates, key=lambda x: x[0])[1:]


def plan(description, table, name, data, *, initial_only=False):
    from revobench_tron2.assembly import Assembly
    from revobench_tron2.kinematics import transform

    x, y, yaw, *seeds = MOUNTS[name]
    start = STARTS.get(name) if initial_only else None
    if start:
        x, y, yaw = start[0]
    base = transform([x, y, table + 0.45], Rotation.from_euler("z", np.pi / 2 + yaw))
    robot = Assembly(description, base)
    p = data["palms"].astype(float)
    n = len(p)
    if (
        p.shape != (n, 1 if name == "pen_spin" else 2, 7)
        or n < (1 if initial_only else 2)
        or not np.isfinite(p).all()
    ):
        raise ValueError("Missing measured palms")
    q = np.zeros((n, 58))
    q[:, :7] = [-0.4, 0.55, 0, -1.35, 0, 0, 0]
    if data["fingers"].shape != (n, p.shape[1], 21):
        raise ValueError("Expected 21 named finger joints for each measured hand")
    errors = []
    names = list(NAMES) + [j for side in ("left", "right") for j in finger_names(side)]
    low, high, speed = limits(robot, names)
    for i, side in enumerate(("left", "right")):
        if i == 0 and name == "pen_spin":
            continue
        col = i if p.shape[1] == 2 else 0
        goals = p[:, col]
        if name == "double_dice_reorient":
            center, rotation = dice_frame(i)
            goals[:, :3] = center + rotation.apply(goals[:, :3] - center)
            goals[:, 3:] = (rotation * Rotation.from_quat(goals[:, 3:])).as_quat()
        chain = Chain(robot, side)
        if initial_only:
            # Seed only the initial simulated articulation. No joint trajectory
            # is calculated or sent to the controller for ServoP.
            if start:
                q0 = np.array([start[i + 1]])
                arm, e = chain.fit(q0, goals[:1], 45, 0)
                if np.linalg.norm(e) > 1e-5:
                    raise ValueError(f"ServoP start does not fit {name} {side} palm")
            else:
                arm, e = initial_arm(chain, goals[0], seeds[i])
        else:
            arm, e = chain.solve(goals, seeds[i])
        q[:, 7 * i : 7 * i + 7] = arm
        errors.append(e)
        q[:, 16 + 21 * i : 37 + 21 * i] = data["fingers"][:, col]
    if not np.isfinite(q).all():
        raise ValueError("Non-finite motion")
    e = np.stack(errors)
    mm = float(np.max(np.linalg.norm(e[:, :, :3], axis=-1)) * 1000)
    deg = float(np.rad2deg(np.max(np.linalg.norm(e[:, :, 3:], axis=-1)) / 0.2))
    if initial_only:
        return (
            robot,
            names,
            q[:1].clip(low, high),
            {
                "task": name,
                "base_z": float(base[2, 3]),
                "base_xy_m": [x, y],
                "yaw_deg": 90 + float(np.degrees(yaw)),
                "initial_palm_mm": mm,
                "initial_palm_deg": deg,
            },
        )
    ratio = float(np.max(abs(np.diff(q[:, :14], axis=0)) * 60 / speed[:14]))
    bounded = q.clip(low, high)
    report = {
        "task": name,
        "frames": n,
        "base_z": float(base[2, 3]),
        "base_xy_m": [x, y],
        "yaw_deg": 90 + float(np.degrees(yaw)),
        "max_palm_mm": mm,
        "max_palm_deg": deg,
        "arm_velocity_ratio": ratio,
        "finger_clip_rad": float(np.max(abs(bounded - q))),
        "ik_passed": mm <= 0.5 and deg <= 0.2 and ratio <= 1,
    }
    return robot, names, bounded, report
