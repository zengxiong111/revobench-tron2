"""Dual-arm simulation control via the isolated tron2-mani-sim V2.8.7 bridge."""

import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager, nullcontext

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

    def __init__(self, loop, client, worker):
        self.loop = loop
        self.client = client
        self.worker = worker

    def _wait(self, future):
        while not future.done():
            self.loop.tick()
        return future.result()

    def ready(self):
        status = self._wait(self.worker.submit(self.client.wait_ready, 30, servo=True))
        self.check_firmware(status)

    @staticmethod
    def check_firmware(status):
        if status.get("firmware") != "2.8.7":
            raise RuntimeError(f"Unexpected controller firmware: {status}")

    def measured(self):
        return np.asarray(self.loop.plant.state().positions, dtype=float)[:14].copy()

    def move_to_start(self, goal, *, servo=False):
        goal = np.array(joint_positions(goal))
        settled = None
        error = ref_error = float("inf")

        def observe(feedback):
            nonlocal settled, error, ref_error
            if feedback.command is None:
                settled = None
                return
            error = np.max(np.abs(self.measured() - goal))
            ref_error = np.max(np.abs(feedback.command.positions[:14] - goal))
            if error < 0.03 and ref_error < 0.002:
                if settled is None:
                    settled = self.loop.steps
            else:
                settled = None

        def arrived():
            return (
                settled is not None
                and (self.loop.steps - settled) * self.loop.plant.dt >= 0.4
            )

        if servo:
            # Inspect the final hold before closing the stream changes the reference.
            ramp = self.loop.run_servo(
                self.client,
                "servo_j",
                self.measured(),
                goal,
                duration=5.0,
                hold=1.0,
                clock="sim",
                on_tick=observe,
            )
            if arrived():
                return {
                    **ramp,
                    "measured_peak_rad": float(error),
                    "reference_peak_rad": float(ref_error),
                }
        else:
            self._wait(
                self.worker.submit(
                    self.client.move_j, goal, duration=5.0, target_group=2
                )
            )
            deadline = time.monotonic() + 25
            while time.monotonic() < deadline:
                observe(self.loop.tick())
                if arrived():
                    return None
        raise TimeoutError(
            f"Initial arm target did not settle: measured={error:.6f}, reference={ref_error:.6f} rad"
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


def require_pool_api():
    """The distribution version alone does not identify the runtime API."""
    try:
        from tron2_sim import ControlRuntime, EmbeddedSession, ResetSpec, VMPool  # noqa: F401
    except ImportError as exc:
        raise RuntimeError(
            "Reinstall tron2-mani-sim from 26ad999 and rebuild the Arm image"
        ) from exc
    return VMPool


def vm_pool(runtime):
    """Create an official single-worker pool, or use an external launcher."""
    if runtime is None:
        return nullcontext(None)
    pool_cls = require_pool_api()
    return pool_cls(size=1, runtime=runtime, timeout=60)


def _activate(arm):
    """Mirror upstream's time-zero handshake for a separately launched pool guest."""
    loop = arm.loop
    state = loop.plant.state()
    deadline = time.monotonic() + 60
    poll = 0.0
    while time.monotonic() < deadline:
        feedback = loop.bridge.exchange(state)
        if (
            feedback.command is not None
            and feedback.receive_count > 15
            and feedback.pose_count
            and time.monotonic() >= poll
        ):
            status = arm.client.status()
            if status["ready"] and status["servo_ready"]:
                arm.check_firmware(status)
                if not np.allclose(
                    feedback.command.positions[:14],
                    state.positions[:14],
                    rtol=0,
                    atol=0.002,
                ):
                    raise RuntimeError("Controller did not hold the reset pose")
                return
            poll = time.monotonic() + 0.05
        time.sleep(loop.period)
    raise TimeoutError("Pooled controller did not activate")


class EmbeddedLoop:
    """Run one host-owned 1 ms PhysX step between official callbacks."""

    def __init__(self, plant, session):
        self.plant, self.session = plant, session
        self.runtime = session.runtime
        self.steps = 0
        self.deadline = time.monotonic()

    def tick(self):
        delay = self.deadline - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        self.deadline = max(self.deadline + self.plant.dt, time.monotonic())
        self.plant.check_contacts()
        self.session.before_step(sim_time_s=self.plant.time)
        self.plant.advance()
        self.steps += 1
        return self.session.after_step(sim_time_s=self.plant.time)


@contextmanager
def connect(
    plant,
    state_port=PORT,
    control_port=CONTROL_PORT,
    *,
    pool=None,
    pool_guest=False,
    embedded=False,
):
    """Own only the lease or bridge, never the caller's simulation stage."""
    if not np.isclose(plant.dt, 0.001):
        raise ValueError("The TRON2 motor plant must use a 1 ms physics step")
    if embedded and pool is None:
        raise ValueError("Embedded sessions require a managed VM")
    if pool is not None:
        if pool_guest:
            raise ValueError("Choose one VM owner")
        lease = (
            pool.attach(plant)
            if embedded
            else pool.acquire(plant, initial=getattr(plant, "initial", None))
        )
        with (
            lease as episode,
            ThreadPoolExecutor(max_workers=1) as worker,
        ):
            if embedded:
                episode.begin_episode(initial=plant.initial)
                loop = EmbeddedLoop(plant, episode)
            else:
                loop = episode.loop
            arm = ArmController(loop, episode.controller, worker)
            arm.check_firmware(episode.controller.status())
            yield arm
        return

    options = {}
    if pool_guest:
        plant.reset()
        options["pool_timeout"] = 60
    with (
        MotorBridge(port=state_port, **options) as bridge,
        ThreadPoolExecutor(max_workers=1) as worker,
    ):
        client = (
            ControllerClient(port=control_port, session=bridge.session)
            if pool_guest
            else ControllerClient(port=control_port)
        )
        arm = ArmController(SimulationLoop(plant, bridge), client, worker)
        if pool_guest:
            _activate(arm)
        else:
            arm.ready()
        yield arm
