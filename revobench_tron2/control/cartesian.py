"""DACH_TRON2A V2.8.7 ServoP in base_Link, using the default controller TCP."""

import numpy as np
from scipy.spatial.transform import Rotation

from revobench_tron2.assembly import mounts


def matrices(poses):
    """PhysX world xyz + xyzw to column-vector transforms."""
    poses = np.asarray(poses, dtype=float)
    result = np.tile(np.eye(4), (len(poses), 1, 1))
    result[:, :3, :3] = Rotation.from_quat(poses[:, 3:]).as_matrix()
    result[:, :3, 3] = poses[:, :3]
    return result


class Cartesian:
    """Map world palms to the two official EE frames, left then right."""

    def __init__(self, robot):
        fixed = mounts(robot)
        self.base_inverse = np.linalg.inv(robot.base)
        self.wrists, offsets = zip(
            *(fixed[s + "_hand_base_link"] for s in ("left", "right"))
        )
        if self.wrists != ("wrist_roll_L_Link", "wrist_roll_R_Link"):
            raise ValueError("Expected Revo3 palms on DACH wrist roll links")
        self.wrist_palm = np.stack(offsets)
        # robot_zeromass_graser.urdf, {L,R}_flange_Joint then {L,R}_ee_Joint.
        # Both have identity rotation, unlike the Revo3 adapter at the flange.
        wrist_ee = np.eye(4)
        wrist_ee[:3, 3] = np.add([-0.0317, 0, -0.0812], [-0.0021, 0, -0.1313])
        self.palm_ee = np.linalg.inv(self.wrist_palm) @ wrist_ee

    def targets(self, palms, previous=None):
        palms = np.asarray(palms, dtype=float)
        if palms.shape != (2, 4, 4) or not np.isfinite(palms).all():
            raise ValueError("Expected two finite world palm transforms")
        ee = self.base_inverse @ palms @ self.palm_ee
        quat = Rotation.from_matrix(ee[:, :3, :3]).as_quat()[:, [3, 0, 1, 2]]
        if previous is not None:
            quat[(quat * previous[:, 3:]).sum(axis=1) < 0] *= -1
        return np.column_stack((ee[:, :3, 3], quat))


class PalmStream:
    """Publish Cartesian targets. A publish acknowledgement is not a tracking check."""

    def __init__(self, robot, control, stream):
        self.frames = Cartesian(robot)
        self.control, self.stream = control, stream
        self.plant = control.loop.plant
        bodies = list(self.plant.view.shared_metatype.link_names)
        self.ids = [bodies.index(n) for n in self.frames.wrists]
        self.errors = []
        self.previous = None

    def measured(self):
        wrists = self.plant.view.get_link_transforms()[0, self.ids]
        return matrices(wrists) @ self.frames.wrist_palm

    def send(self, palms):
        goal = self.frames.targets(palms, self.previous)
        job = self.control.worker.submit(
            self.stream.servo_p, goal.ravel(), target_group=2
        )
        if not self.control._wait(job):
            raise RuntimeError("ServoP publication failed")
        self.previous = goal

    def observe(self, palms):
        actual = self.measured()
        mm = 1000 * np.linalg.norm(actual[:, :3, 3] - palms[:, :3, 3], axis=1)
        relative = actual[:, :3, :3].transpose(0, 2, 1) @ palms[:, :3, :3]
        deg = np.degrees(Rotation.from_matrix(relative).magnitude())
        if not np.isfinite([mm, deg]).all():
            raise RuntimeError("Non-finite palm feedback")
        self.errors.append((mm, deg))

    def metrics(self):
        if not self.errors:
            return {}
        mm, deg = np.asarray(self.errors).transpose(1, 0, 2)
        return {
            "palm_rmse_mm": float(np.sqrt(np.mean(mm**2))),
            "palm_peak_mm": float(mm.max()),
            "palm_peak_deg": float(deg.max()),
            "final_palm_mm": float(mm[-1].max()),
            "final_palm_deg": float(deg[-1].max()),
        }
