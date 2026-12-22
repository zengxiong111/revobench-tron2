"""DACH_TRON2A V2.8.7 ServoP in base_Link, using the default controller TCP."""

import time

import numpy as np
from scipy.spatial.transform import Rotation
from tron2_sim import ControlRejected

from revobench_tron2.assembly import mounts


def matrices(poses):
    """PhysX world xyz + xyzw to column-vector transforms."""
    poses = np.asarray(poses, dtype=float)
    result = np.tile(np.eye(4), (len(poses), 1, 1))
    result[:, :3, :3] = Rotation.from_quat(poses[:, 3:]).as_matrix()
    result[:, :3, 3] = poses[:, :3]
    return result


def interpolate(a, b, t):
    """Interpolate a pair of world poses along the shorter SO(3) arcs."""
    delta = Rotation.from_matrix(b[:, :3, :3] @ a[:, :3, :3].transpose(0, 2, 1))
    out = a.copy()
    out[:, :3, 3] += t * (b[:, :3, 3] - a[:, :3, 3])
    out[:, :3, :3] = (
        Rotation.from_rotvec(t * delta.as_rotvec()).as_matrix() @ a[:, :3, :3]
    )
    return out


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
        self.policy_errors = []
        self.previous = None
        self.checks = self.holds = 0
        self.arrivals = []
        self.runtime = control.loop.runtime
        self.last_fk = self.runtime.snapshot().fk_seq if self.runtime else 0
        self.last_observation = None
        self.fk_errors = []
        self.started_ns = None

    def measured(self):
        wrists = self.plant.view.get_link_transforms()[0, self.ids]
        return matrices(wrists) @ self.frames.wrist_palm

    def send(self, palms):
        goal = self.frames.targets(palms, self.previous)
        if self.started_ns is None:
            self.started_ns = time.monotonic_ns()
        job = self.control.worker.submit(
            self.stream.servo_p, goal.ravel(), target_group=2
        )
        if not self.control._wait(job):
            raise ControlRejected("ServoP publication failed")
        self.previous = goal

    @staticmethod
    def error(actual, palms):
        mm = 1000 * np.linalg.norm(actual[:, :3, 3] - palms[:, :3, 3], axis=1)
        relative = actual[:, :3, :3].transpose(0, 2, 1) @ palms[:, :3, :3]
        deg = np.degrees(Rotation.from_matrix(relative).magnitude())
        if not np.isfinite([mm, deg]).all():
            raise RuntimeError("Non-finite palm feedback")
        return mm, deg

    def observe(self, palms, requested=None):
        actual = self.measured()
        if self.runtime is not None:
            self._observe_fk(actual, time.monotonic_ns())
        self.errors.append(self.error(actual, palms))
        if requested is not None:
            self.policy_errors.append(self.error(actual, requested))

    def _observe_fk(self, actual, now):
        """Pair each new FK with the closest observation around its host receipt."""
        current = (now, self.previous, actual)
        last, self.last_observation = self.last_observation, current
        frame = self.runtime.snapshot()
        if (
            frame.fk_seq <= self.last_fk
            or frame.ee_pose is None
            or frame.fk_age_ms is None
        ):
            return
        self.last_fk = frame.fk_seq
        received = frame.host_rx_ns - round(frame.fk_age_ms * 1e6)
        if not self.started_ns <= received <= now or now - received > 50_000_000:
            return
        stamp, command, measured = min(
            (last or current, current), key=lambda obs: abs(obs[0] - received)
        )
        # Controller poses use xyz+wxyz, PhysX uses xyz+xyzw.
        order = [0, 1, 2, 4, 5, 6, 3]
        target = matrices(command[:, order])
        fk = matrices(np.asarray(frame.ee_pose).reshape(2, 7)[:, order])
        tcp = self.frames.base_inverse @ measured @ self.frames.palm_ee
        self.fk_errors.append(
            (self.error(target, fk), self.error(fk, tcp), abs(stamp - received) / 1e6)
        )

    def _runtime_metrics(self):
        if self.runtime is None:
            return {}
        result = {
            "runtime_health": self.runtime.health().to_dict(),
            "discarded_wall_steps": getattr(
                self.control.loop, "discarded_wall_steps", None
            ),
            "fk_samples": len(self.fk_errors),
            "fk_pair_max_ms": max((row[2] for row in self.fk_errors), default=None),
        }
        for i, name in enumerate(("command_fk", "fk_physx")):
            errors = [row[i] for row in self.fk_errors]
            result[name + "_rmse_mm"] = result[name + "_peak_deg"] = None
            if errors:
                mm, deg = np.asarray(errors).transpose(1, 0, 2)
                result[name + "_rmse_mm"] = float(np.sqrt(np.mean(mm**2)))
                result[name + "_peak_deg"] = float(deg.max())
        return result

    @staticmethod
    def _within(mm, deg, active, tolerance):
        return bool(
            np.all((mm[active] <= tolerance[0]) & (deg[active] <= tolerance[1]))
        )

    def arrived(self, goal, active, tolerance=(6.0, 3.0)):
        return self._within(*self.error(self.measured(), goal), active, tolerance)

    def settle(self, goal, active, hz, hold, phase, tolerance=(6.0, 3.0)):
        """Require two consecutive in-tolerance measurements before closing."""
        self.checks += 1
        stable = 0
        deadline = round(0.4 * hz)
        for i in range(deadline + 1):
            mm, deg = self.error(self.measured(), goal)
            stable = stable + 1 if self._within(mm, deg, active, tolerance) else 0
            if stable >= 2 or i == deadline:
                # observe() sampled the same physics step against the unmodified policy.
                raw_mm, raw_deg = (
                    self.policy_errors[-1] if self.policy_errors else (mm, deg)
                )
                self.arrivals.append(
                    {
                        "phase": phase,
                        "passed": stable >= 2,
                        "hold_frames": i,
                        "hands": {
                            side: {
                                "mm": float(mm[k]),
                                "deg": float(deg[k]),
                                "policy_mm": float(raw_mm[k]),
                                "policy_deg": float(raw_deg[k]),
                            }
                            for k, side in enumerate(("left", "right"))
                            if active[k]
                        },
                    }
                )
                if stable >= 2:
                    return
                raise RuntimeError("Palm arrival timeout before " + phase)
            hold()
            self.holds += 1

    def metrics(self):
        if not self.errors:
            return self._runtime_metrics()
        mm, deg = np.asarray(self.errors).transpose(1, 0, 2)
        policy, angle = np.asarray(self.policy_errors or self.errors).transpose(1, 0, 2)
        return {
            **self._runtime_metrics(),
            "arrival_checks": self.checks,
            "arrivals": self.arrivals,
            "hold_frames": self.holds,
            "policy_rmse_mm": float(np.sqrt(np.mean(policy**2))),
            "policy_peak_mm": float(policy.max()),
            "policy_peak_deg": float(angle.max()),
            "palm_rmse_mm": float(np.sqrt(np.mean(mm**2))),
            "palm_peak_mm": float(mm.max()),
            "palm_peak_deg": float(deg.max()),
            "final_palm_mm": float(mm[-1].max()),
            "final_palm_deg": float(deg[-1].max()),
        }
