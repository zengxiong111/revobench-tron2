"""Dual-arm simulation control via the isolated tron2-mani-sim V2.8.7 bridge."""

import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager

import numpy as np
from tron2_sim import NAMES, ControllerClient, MotorBridge
from tron2_sim.motion import joint_positions
from tron2_sim.protocol import CONTROL_PORT, PORT
from tron2_sim.runner import SimulationLoop


def split_action(q):
    """Split an already retargeted RevoBench [left, right] x [7 arm, 21 hand] action."""
    q = np.asarray(q, dtype=float)
    if q.shape != (2, 28) or not np.isfinite(q).all():
        raise ValueError("Expected a finite (2, 28) retargeted action in radians")
    return q[:, :7].flatten(), q[:, 7:].copy()


def order_arms(names, path):
    """Order 14 arm targets by protocol names. Head channels are feedback only here."""
    names = tuple(names)
    path = np.asarray(path, dtype=float)
    if len(names) != 14 or set(names) != set(NAMES[:14]):
        raise ValueError("Expected the 14 unique TRON2 arm joints")
    if (
        path.ndim != 2
        or path.shape[1] != 14
        or not len(path)
        or not np.isfinite(path).all()
    ):
        raise ValueError("Expected a nonempty finite [frames, 14] path")
    return path[:, [names.index(n) for n in NAMES[:14]]]


class ArmController:
    """Keep physics on the caller thread while Move and Servo requests are in flight."""

    def __init__(self, plant, bridge, client, worker):
        self.loop = SimulationLoop(plant, bridge, rate=300)
        self.client = client
        self.worker = worker

    def _wait(self, future):
        while not future.done():
            self.loop.tick()
        return future.result()

    def ready(self):
        status = self._wait(self.worker.submit(self.client.wait_ready, 30, servo=True))
        if status.get("firmware") != "2.8.7":
            raise RuntimeError(f"Unexpected controller firmware: {status}")

    def measured(self):
        return np.asarray(self.loop.plant.state().positions, dtype=float)[:14].copy()

    def move_to_start(self, goal):
        goal = np.array(joint_positions(goal))
        self._wait(
            self.worker.submit(self.client.move_j, goal, duration=5.0, target_group=2)
        )
        deadline = time.monotonic() + 25
        settled = None
        while time.monotonic() < deadline:
            feedback = self.loop.tick()
            if feedback.command is None:
                continue
            error = np.max(np.abs(self.measured() - goal))
            ref_error = np.max(np.abs(feedback.command.positions[:14] - goal))
            if error < 0.03 and ref_error < 0.002:
                t = self.loop.steps * self.loop.plant.dt
                if settled is None:
                    settled = t
                if t - settled >= 0.4:
                    return
            else:
                settled = None
        raise TimeoutError(
            f"MoveJ did not settle at the initial arm target: {self.measured() - goal}"
        )

    def track(self, names, path, hz=60, *, on_frame=None, preposition=True):
        """Move to the first target and publish each ServoJ frame while exchanging feedback."""
        q = order_arms(names, path)
        if not np.isfinite(hz) or hz <= 0:
            raise ValueError("Invalid trajectory rate")
        if preposition:
            self.move_to_start(q[0])
        samples = []
        with self.client.servo_stream() as stream:
            start = self.loop.steps
            for i, goal in enumerate(q):
                while (self.loop.steps - start) * self.loop.plant.dt < i / hz:
                    self.loop.tick()
                if on_frame is not None:
                    on_frame()
                samples.append(self.measured())
                if not self._wait(
                    self.worker.submit(stream.servo_j, goal, target_group=2)
                ):
                    raise RuntimeError(f"ServoJ failed at frame {i}")
            # Hold until the measured joints settle, not merely until publication.
            hold = self.loop.steps
            window = []
            while (self.loop.steps - hold) * self.loop.plant.dt < 1.0:
                if not self._wait(
                    self.worker.submit(stream.servo_j, q[-1], target_group=2)
                ):
                    raise RuntimeError("ServoJ hold failed")
                until = self.loop.steps + round(1 / hz / self.loop.plant.dt)
                while self.loop.steps < until:
                    self.loop.tick()
                    if (self.loop.steps - hold) * self.loop.plant.dt >= 0.8:
                        window.append(self.measured())
        error = np.asarray(samples) - q
        result = {
            "frames": len(q),
            "tracking_rmse_rad": float(np.sqrt(np.mean(error**2))),
            "tracking_peak_rad": float(np.max(np.abs(error))),
            "settled_peak_rad": float(np.max(np.abs(np.asarray(window) - q[-1]))),
            "motor_steps": self.loop.steps,
        }
        if (
            not np.isfinite(list(result.values())).all()
            or result["settled_peak_rad"] >= 0.03
        ):
            raise RuntimeError(f"Tracking check failed: {result}")
        return result


@contextmanager
def connect(plant, state_port=PORT, control_port=CONTROL_PORT):
    """The caller owns the simulator. Only connect to a local isolated guest."""
    if not np.isclose(plant.dt, 0.001):
        raise ValueError("The TRON2 motor plant must use a 1 ms physics step")
    with (
        MotorBridge(port=state_port) as bridge,
        ThreadPoolExecutor(max_workers=1) as worker,
    ):
        arm = ArmController(plant, bridge, ControllerClient(port=control_port), worker)
        arm.ready()
        yield arm
