"""ServoP-only planar mounts and nominal arm seeds for the default grasps.

Each row gives (world X, world Y, yaw offset), then two seven-joint seeds.
Positions are in metres and angles in radians. The physical height is always
derived from the table. These seeds are refined only at the initial pose.
"""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

STARTS = {
    "cup_hang": (
        (-0.182105, -0.023804, 0.656418),
        (-0.851477, 0.134081, -1.375073, -1.451083, -1.339455, 0.588198, -0.289586),
        (-1.632712, -1.946804, 2.690016, -0.970144, -0.021201, 0.085788, -1.114839),
    ),
    "insert_pipette": (
        (-0.021837, -0.108731, -0.014641),
        (-1.473734, 0.828684, -2.400468, -1.325406, 0.181400, 0.754058, 0.827081),
        (-1.006094, -0.932434, 1.471755, -1.179934, 0.564232, 0.510412, -0.356363),
    ),
    "kitchen": (
        (-0.056628, -0.015281, -0.086332),
        (-0.035227, 0.866720, -0.244874, -1.790917, -1.290526, 0.495543, -0.197805),
        (-1.211006, -1.083078, 1.930131, -1.393794, 0.321029, 0.602402, -0.607583),
    ),
    "lift_kettle_lid": (
        (-0.081856, 0.062059, -0.299385),
        (0.272241, 0.172995, 0.804799, -2.113977, -1.631025, -0.315917, -0.258691),
        (-1.230495, -1.018096, 1.945933, -1.413325, 0.422039, 0.508612, -0.609338),
    ),
    "lift_pot_lid": (
        (-0.128847, 0.165106, -0.060499),
        (0.563931, 0.778103, -0.174240, -2.316241, -1.727106, 0.766089, -0.373841),
        (-0.711419, -1.516245, 1.721154, -1.547707, 0.250152, 0.480996, -1.023810),
    ),
    "real2sim_desk_tidy": (
        (-0.067065, -0.064852, -0.354832),
        (-2.841506, 2.048246, -3.045038, -1.774409, -1.202959, 0.608902, -0.152618),
        (-1.156673, -0.602906, 1.636403, -0.904169, 0.571750, 0.268252, -0.443133),
    ),
    "solve_burr_puzzle": (
        (0.028734, -0.119338, 0.234140),
        (1.749476, 2.451286, 0.805467, -0.879559, 0.099258, 0.412055, 0.716734),
        (-0.831887, -1.175039, 1.418157, -1.441169, 0.427777, 0.785398, -0.404164),
    ),
    "swap_dslr_lens": (
        (-0.166287, -0.153427, 0.217678),
        (-1.008132, 0.333551, -1.377051, -1.137784, -0.995954, 0.687756, -0.068252),
        (-0.885144, -0.878458, 0.009008, -0.126365, 1.745329, -0.328171, -0.704869),
    ),
}


@dataclass(frozen=True)
class Pickup:
    # SI units. Pivot is a world-axis vector from palm to the grasp centre.
    height: float
    descent: float
    turn: tuple
    pivot: tuple
    shift: tuple
    side: int = 1

    def apply(self, goal, *, locked=False):
        hand = goal[self.side]
        t = (
            1.0
            if locked
            else np.clip(1 - (hand[2, 3] - self.height) / self.descent, 0, 1)
        )
        if t <= 0:
            return
        r = Rotation.from_rotvec(t * np.array(self.turn))
        hand[:3, :3] = r.as_matrix() @ hand[:3, :3]
        hand[:3, 3] += self.pivot - r.apply(self.pivot) + t * np.array(self.shift)


# Corrections blend in during descent and out during withdrawal. Keep the
# relative grip on vertical lid sliders until the fingers have opened.
LIDS = {
    "lift_kettle_lid": Pickup(
        1.140,
        0.077,
        (0.017, -0.003, -0.071),
        (-0.077, 0.015, -0.142),
        (-0.002, 0.003, -0.002),
    ),
    "lift_pot_lid": Pickup(
        1.030,
        0.080,
        (-0.055, -0.025, -0.065),
        (-0.15, 0.015, -0.12),
        (0.004, 0.004, -0.002),
    ),
}
HAMMER = Pickup(0.887, 0.18, (-0.16, -0.13, -0.20), (-0.125, 0, -0.044), (0, 0, 0.018))
PAPER = Pickup(0.947, 0.075, (0, 0, 0), (0, 0, 0), (0.004, -0.004, 0.029))
KEY = Pickup(0.985, 0.095, (0.145, -0.014, -0.071), (-0.081, 0.042, -0.10), (0, 0, 0))
LENS = Pickup(
    0.975, 0.038, (0.026, 0.18, 0.265), (-0.079, 0.02, -0.117), (0.008, 0, 0.006)
)
CAMERA = Pickup(
    0.896, 0.108, (-0.26, -0.05, -0.13), (0, 0, 0), (-0.034, -0.018, 0.050), side=0
)


def align_pickup(task, goal, label):
    if task in LIDS:
        if label in ("Lowering hand", "Withdrawing"):
            LIDS[task].apply(goal)
        elif label in ("Grasping", "Lifting lid", "Lowering lid", "Releasing"):
            LIDS[task].apply(goal, locked=True)
    elif task == "hammer" and label in ("Reaching", "Lowering", "Grasping", "Lifting"):
        HAMMER.apply(goal)
    elif task == "real2sim_desk_tidy" and label in ("Lower", "Grip", "Lift"):
        if goal[1, 1, 3] < 0.37:
            PAPER.apply(goal)
    elif task == "solve_burr_puzzle" and label in (
        "Lower",
        "Reach left",
        "Clamp frame",
        "Reach right",
        "Grip key",
        "Extract",
        "Hold clear",
        "Lift",
    ):
        KEY.apply(goal)
    elif task == "swap_dslr_lens" and label not in ("Prepare", "Reach"):
        LENS.apply(goal)
        CAMERA.apply(goal)


def finger_targets(task, command, item=None):
    """Leave the native interpolation state intact, including both arm seeds."""
    if task == "real2sim_desk_tidy" and item in ("paper_ball_1", "paper_ball_2"):
        # Shorten the open finger span over neighbouring paper. Fade to
        # the exact native closed grip as thumb opposition reaches 1.4 rad.
        target = command.copy()
        right = target[1, 7:]
        weight = np.clip(min((right[0] - 0.35) / 0.8, (1.4 - right[0]) / 0.25), 0, 1)
        right[5:].reshape(4, 4)[:, 1:] += weight * np.array([0.40, 0.42, 0.27])
        return target
    if task not in LIDS:
        return command
    target = command.copy()
    right = target[1, 7:]
    if task == "lift_pot_lid":
        # Keep the thumb opposed while the other two fingers close around the knob.
        weight = np.clip((right[1] - 0.28) / 0.70, 0, 1)
        right[[0, 3, 4]] += weight * np.array([0.13, 0.20, 0.20])
        return target
    # Blend with thumb opposition. Spread the three curled fingers away
    # from the index as the pinch forms, then undo this on return home.
    weight = np.clip((right[0] - 0.35) / 1.1, 0, 1)
    right[[9, 13, 17]] -= weight * np.array([0.21, 0.115, 0.05])
    right[6] += weight * 0.025
    return target
