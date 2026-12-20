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


class HammerActions(PalmActions):
    """Align the loaded hand with the live hammer face and nail."""

    def translate(self, delta, ticks, status):
        if status == "Raising":
            # The first, empty-handed raise uses move(). Share the loaded
            # wrist turn with the second raise to avoid a single large flip.
            # Start travelling to the nail now, keeping the head lower.
            goal = self.shift(
                self.target,
                [[0, 0, 0], [-0.036, 0, 0.07]],
                [[0, 0, 0], [-0.4, 0.21, 0.05]],
            )
            yield from self.move(goal, ticks, status)
            return
        yield from super().translate(delta, ticks, status)

    def move(self, goal, ticks, label):
        if label == "Lifting":
            # Turn progressively while the middle pad still supports the handle.
            goal = self.shift(goal, np.zeros((2, 3)), [[0, 0, 0], [-0.38, 0.18, 0.08]])
            ticks = 235
        elif label == "Turning":
            ticks = 162
            # Yaw around the downward normal leaves the striking direction
            # unchanged. Aim above the nail with room for the native approach.
            palm = self.palms(self.target)[1, :3, 3]
            face, normal = self.task.face()
            swing, _ = Rotation.align_vectors([0, 0, -1], normal)
            turn = Rotation.from_euler("z", 0.40) * swing
            center = self.task.nail_top() + [0, 0, 0.15]
            delta = center + turn.apply(palm - face) - palm
            goal = self.shift(
                self.target, [[0, 0, 0], delta], [[0, 0, 0], turn.as_rotvec()]
            )
        yield from super().move(goal, ticks, label)


class HammerStroke:
    """Return to the pre-impact waypoint without amplifying wrist error."""

    def place(self, sim, height, ticks, label):
        if label == "Striking":
            self._aimed = sim.target.copy()
        if label == "Retracting":
            # A fresh face alignment after impact can drive J7 further
            # into its limit. Reverse the stroke with the fingers closed.
            yield from sim.move(self._aimed, ticks, label)
            return
        yield from super().place(sim, height, ticks, label)
        if label == "Aiming":
            # Do not chase a dropped hammer into the next correction.
            self.check_grip()


class BurrActions(PalmActions):
    """Keep the native grip, frame drift, saddle and socket checks."""

    def translate(self, delta, ticks, status):
        if status == "Extract":
            # Counter the frame's +X drift. The key needs a slight upward
            # component to avoid wedging against the remaining bars.
            delta = np.asarray(delta) + [
                [-0.003, 0.001, 0],
                [0.006, 0.001, 0.002],
            ]
        elif status == "Extract post":
            # The pinch tilts the post against the frame. Correct around
            # its measured centre while taking the first 13 mm of travel.
            pose = self.task.blocks.get_transforms()[self.task.post]
            radius = self.palms(self.target)[1, :3, 3] - pose[:3]
            tilt = Rotation.from_quat(pose[3:]).as_rotvec()
            correction = -tilt * [0.8, 0.7, 0.95]
            turn = Rotation.from_rotvec(correction)
            # Offset the lower end away from the slot edge before it clears.
            rise = np.array([-0.002, 0.002, 0.013])
            start = self.shift(
                self.target,
                [[0, 0, 0], turn.apply(radius) - radius + rise],
                [[0, 0, 0], correction],
            )
            yield from self.move(start, 48, status)
            delta = np.asarray(delta) + [[0, 0, 0], [0.004, -0.004, 0.005]]
            delta[1, 2] -= rise[2]
        yield from super().translate(delta, ticks, status)

    def move(self, goal, ticks, label):
        if label == "Pinch":
            # Continue the native post_pinch line from 0.89 to 0.975.
            # This changes only the thumb and index position targets.
            goal = goal.copy()
            goal[1, 7:16] += 0.085 * np.array(
                [-0.06, 0.36, 0.56, 0.46, 0.26, 0, 0.60, 0.82, 0.36]
            )
        elif label == "Release key":
            # Approach the supports while clamped. The finger hull guard
            # still limits descent as the middle finger nears the tabletop.
            low = self.shift(self.target, [[0, 0, 0], [0.009, 0.001, -0.018]])
            yield from super().move(low, 36, "Align")
            # Compensate for the thumb pushing the key sideways as the
            # pinch opens. Keep the left hand on the frame throughout.
            mid = self.shift(low, [[0, 0, 0], [0.001, -0.005, -0.002]])
            mid[1, 7:] += 0.4 * (goal[1, 7:] - mid[1, 7:])
            yield from super().move(mid, 24, label)
            opened = mid.copy()
            opened[1, 7:] = goal[1, 7:]
            goal, ticks = opened, 28
        yield from super().move(goal, ticks, label)


class CupCarry:
    """Retain native rack sensing and checks while choosing reachable cup roll."""

    def seat(self, tip, axis):
        # Lower the cup wall onto the branch before pushing the rack.
        # Native capture() remeasures the actual branch and support each step.
        yield from super().seat(tip + [0.009, 0.004, -0.012], axis)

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
