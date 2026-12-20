"""Run native skill state machines with world-space palm waypoints."""

import numpy as np
from scipy.spatial.transform import Rotation

from revobench_tron2.control.cartesian import interpolate

DIRECT_TASKS = frozenset(
    {
        "cup_hang",
        "lift_pot_lid",
        "insert_pipette",
        "swap_dslr_lens",
        "hammer",
        "kitchen",
        "real2sim_desk_tidy",
        "solve_burr_puzzle",
    }
)

# Native skills copy and overwrite individual 7-element arm rows, including
# passing them through PCHIP. Offset qw outside the native joint range to
# distinguish xyz + xyzw poses from authored joint templates after copying.
_TAG = 8.0


class PalmActions:
    """Mixin for Manipulation. Only authored keyframes require native FK."""

    def palms(self, q):
        packed = q[:, 6] > _TAG / 2
        if packed.all():
            goal = np.tile(np.eye(4), (2, 1, 1))
        else:
            templates = q.copy()
            templates[packed, :7] = self.home[packed, :7]
            goal = super().palms(templates)
        if packed.any():
            quat = q[packed, 3:7].copy()
            quat[:, 3] -= _TAG
            goal[packed, :3, :3] = Rotation.from_quat(quat).as_matrix()
            goal[packed, :3, 3] = q[packed, :3]
        return goal

    @staticmethod
    def _encode(q, poses, previous):
        out = q.astype(float, copy=True)
        quat = Rotation.from_matrix(poses[:, :3, :3]).as_quat()
        # Match quaternion signs across the cup skill's spline knots.
        prior = previous[:, 3:7].copy()
        prior[:, 3] -= _TAG
        flip = (previous[:, 6] > _TAG / 2) & ((prior * quat).sum(axis=1) < 0)
        quat[flip] *= -1
        out[:, :3] = poses[:, :3, 3]
        out[:, 3:7] = quat
        out[:, 6] += _TAG
        return out

    def shift(self, q, delta, rotation=None):
        goal = self.palms(q)
        goal[:, :3, 3] += delta
        if rotation is not None:
            goal[:, :3, :3] = (
                Rotation.from_rotvec(rotation).as_matrix() @ goal[:, :3, :3]
            )
        return self._encode(q, goal, q)

    def move(self, goal, ticks, label):
        item = getattr(self.task, "target", None)
        if item == "pipette" and label == "Turning":
            # Roll around the vertical through the tip, keeping the insertion
            # point fixed. Subsequent corrections still use the measured tip.
            off = self.palms(goal)[0, :3, 3] - [-0.08, 0.55, 1.004]
            yaw = np.array([0.0, 0.0, 0.55])
            delta = Rotation.from_rotvec(yaw).apply(off) - off
            goal = self.shift(goal, [delta, [0, 0, 0]], [yaw, [0, 0, 0]])
        elif item == "over_ear_headphones" and label == "Relax":
            # Unhook the thumb below the arch before extending the fingers.
            goal = goal.copy()
            goal[1, 7:12] = [1.25, 0.04, 0.05, 0.05, 0.03]
            ticks = 14
        elif item == "over_ear_headphones" and label == "Release":
            # Pull away from the arch with the fingers still curled, then
            # open at the new pose. The native support checks run afterwards.
            release = self.shift(goal, [[0, 0, 0], [0.035, -0.02, 0.018]])
            clear = release.copy()
            clear[1, 7:] = self.target[1, 7:]
            yield from super().move(clear, 32, label)
            goal = release
            ticks = 30
        elif item == "over_ear_headphones" and label == "Rest":
            goal = self.target
        elif item == "smartphone" and label in ("Relax", "Release"):
            # Finish opening while the phone is still settling on the pad.
            ticks = 9 if label == "Relax" else 12
        elif (
            item
            in ("paper_ball_1", "paper_ball_2", "smartphone", "over_ear_headphones")
            and label == "Grip"
        ):
            ticks = 54
        yield from super().move(goal, ticks, label)

    def interpolate(self, goal, ticks):
        initial = self.target
        a, b = self.palms(initial), self.palms(goal)
        previous = initial
        for t in np.arange(1, ticks + 1) / ticks:
            u = t**3 * (10 + t * (6 * t - 15))
            fingers = initial + (goal - initial) * u
            previous = self._encode(fingers, interpolate(a, b, u), previous)
            yield previous


class CupCarry:
    """Retain native rack sensing and checks while choosing reachable cup roll."""

    def carry(self, goal, rotation, ticks, label):
        if label == "Turning cup":
            # Rotate around the cup's own axis. The opening still faces
            # the branch, with travel left in both wrist joints.
            rotation = rotation * Rotation.from_rotvec([0, 0, 2.02])
        elif label == "Seating cup":
            # Keep the measured roll and load the wall before withdrawing.
            # Only the requested opening direction matters to this alignment.
            goal = goal + [0, 0, -0.007]
            measured = Rotation.from_quat(self.cup.get_transforms()[0, 3:])
            swing, _ = Rotation.align_vectors(
                [rotation.as_matrix()[:, 2]], [measured.as_matrix()[:, 2]]
            )
            rotation = swing * measured
        yield from super().carry(goal, rotation, ticks, label)
