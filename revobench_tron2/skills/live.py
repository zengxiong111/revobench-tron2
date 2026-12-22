"""Drive a separate TRON2 PhysX scene and evaluate native tasks on its live sensors."""

from types import SimpleNamespace

import numpy as np
from pxr import Usd
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation
from tron2_sim import NAMES, ControllerFault, ControlRejected

from revobench_tron2.assembly import ROBOT, mounts
from revobench_tron2.control.approach import finger_targets
from revobench_tron2.control.cartesian import PalmStream, interpolate
from revobench_tron2.control.clearance import SceneGuard
from revobench_tron2.control.controller import connect
from revobench_tron2.control.payload import Payload
from revobench_tron2.control.plant import attached, compliant_pads
from revobench_tron2.skills.motion import Chain, dice_frame, limits
from revobench_tron2.skills.palms import (
    DIRECT_TASKS,
    BurrActions,
    CupCarry,
    HammerActions,
    HammerStroke,
    PalmActions,
)
from revobench_tron2.skills.reference import (
    ObjectTracks,
    controllers,
    save_motion,
    sequence,
)

TRANSIT = {
    "Approach",
    "Approaching",
    "Approaching tower",
    "Raising hands",
    "Reaching",
    "Reach",
    "Reach left",
    "Returning home",
    "Clearing wand",
    "Lowering",
    "Lower",
    "Lowering hands",
    "Lowering hand",
}
# Broad handles and rim support allow a larger approach envelope than
# tool and fingertip pinches. Task contact checks remain independent.
BROAD_GRIPS = {"carry_dutch_oven", "power_drill", "stack_blocks", "wooden_labyrinth"}
GRASPS = {
    "Grasping",
    "Gripping",
    "Grip",
    "Pinch",
    "Clamp",
    "Clamp frame",
    "Gripping frame",
    "Grip key",
    "Pinching",
    "Wrapping fingers",
}


class Contacts:
    def __init__(self, view, dt):
        self.view, self.dt = view, dt

    def get_contact_force_matrix(self, dt):
        # The upstream argument is a 480 Hz tick. Impulses here represent 1 ms.
        return self.view.get_contact_force_matrix(self.dt)


class Views:
    def __init__(self, tensor, hand):
        self.tensor, self.hand = tensor, hand
        self.create_rigid_body_view = tensor.create_rigid_body_view
        self.create_articulation_view = tensor.create_articulation_view

    def path(self, value):
        if isinstance(value, str):
            if value.startswith("/revotron_bimanual/"):
                return ROBOT + "/" + self.hand.links[value.split("/")[-1]]
            return value
        return [self.path(item) for item in value]

    def create_rigid_contact_view(self, paths, filters):
        view = self.tensor.create_rigid_contact_view(
            self.path(paths), self.path(filters)
        )
        return Contacts(view, self.hand.plant.dt)


class Hands:
    """Expose virtual palm frames on the two fixed wrist mounts and named finger data."""

    def __init__(self, plant, robot, spin):
        self.plant = plant
        view = plant.view
        self.get_material_properties = view.get_material_properties
        self.set_material_properties = view.set_material_properties
        bodies = list(view.shared_metatype.link_names)
        self.links = {n: n for n in bodies if n.startswith(("left_", "right_"))}
        self.offsets = {}

        for i, side in enumerate(("left", "right")):
            for k, name in enumerate(NAMES[7 * i : 7 * i + 6], 1):
                self.links[f"Link{k}_{side[0].upper()}"] = robot.joints[name][1]
            palm = side + "_hand_base_link"
            body, offset = mounts(robot)[palm]
            self.offsets[len(self.links)] = offset
            self.links[palm] = body
        self.index = [bodies.index(n) for n in self.links.values()]
        self.spin = spin
        self.virtual = np.zeros((2, 28))
        self.fingers = plant.fingers[21:] if spin else plant.fingers
        self.names = [view.shared_metatype.dof_names[i] for i in self.fingers]
        self.low, self.high = view.get_dof_limits()[0, self.fingers].T

    def get_link_transforms(self):
        poses = self.plant.view.get_link_transforms()[:, self.index].copy()
        for i, offset in self.offsets.items():
            p = poses[0, i]
            r = Rotation.from_quat(p[3:])
            p[:3] += r.apply(offset[:3, 3])
            p[3:] = (r * Rotation.from_matrix(offset[:3, :3])).as_quat()
        return poses

    def get_dof_limits(self):
        return self.plant.view.get_dof_limits()[:, self.fingers]

    def get_dof_positions(self):
        current = self.plant.view.get_dof_positions()[:, self.fingers]
        if self.spin:
            return current
        # Native command interpolation runs in its original 2x28 coordinates.
        # Arm values here are command seeds only. Palm feedback uses live FK.
        q = self.virtual.copy()
        q[:, 7:] = current.reshape(2, 21)
        return q.reshape(1, 56)

    def write(self, attr, q, ids):
        values = q.ravel() if self.spin else q.reshape(2, 28)[:, 7:].ravel()
        if not np.isfinite(values).all():
            raise RuntimeError("Non-finite finger command")
        if attr != "velocities":
            values = np.clip(values, self.low, self.high)
        view = self.plant.view
        full = getattr(view, "get_dof_" + attr)().copy()
        full[0, self.fingers] = values
        getattr(view, "set_dof_" + attr)(full, ids)

    def set_dof_positions(self, q, ids):
        self.virtual = q.reshape(2, 28).copy()
        self.write("positions", q, ids)

    def set_dof_velocities(self, q, ids):
        self.write("velocities", q, ids)

    def set_dof_position_targets(self, q, ids):
        self.write("position_targets", q, ids)


def reset_dice(tensor):
    for i, suffix in enumerate(("a", "b")):
        die = tensor.create_rigid_body_view("/die_" + suffix)
        pose = die.get_transforms().copy()
        center, rot = dice_frame(i)
        pose[0, :3] = center + rot.apply(pose[0, :3] - center)
        pose[0, 3:] = (rot * Rotation.from_quat(pose[0, 3:])).as_quat()
        die.set_transforms(pose, np.array([0], np.int32))


def bind(args, scene, model, plant, tensor, robot):
    catalog = controllers()
    from revobench.penspin import PenSpin, Policy
    from revobench.physics import Manipulation

    spin = args.task == "pen_spin"

    class MountedPenSpin(PenSpin):
        def state(self):
            # The upstream pen policy assumes a stationary hand base. The TRON2
            # wrist moves under load, so express every observation in its live frame.
            index = self.meta.link_names.index("right_hand_base_link")
            base = self.hand.get_link_transforms()[0, index]
            self.origin = base[:3].copy()
            self.palm = Rotation.from_quat(base[3:]).inv()
            self.gravity = self.palm.apply([0, 0, -1])
            return super().state()

    actions = {"hammer": HammerActions, "solve_burr_puzzle": BurrActions}.get(
        args.task, PalmActions
    )

    class DirectManipulation(actions, Manipulation):
        pass

    cls = MountedPenSpin if spin else Manipulation
    if args.arm_mode == "servop" and args.task in DIRECT_TASKS:
        cls = DirectManipulation
    # The PhysX stage belongs to the motor bridge, so skip the source robot loader.
    sim = cls.__new__(cls)
    sim.stage = Usd.Stage.Open(str(scene))
    sim.edits = sim.stage.GetSessionLayer()
    sim.stage.SetEditTarget(sim.edits)
    sim.hand = Hands(plant, robot, spin)
    sim.meta = SimpleNamespace(
        link_names=list(sim.hand.links), dof_names=sim.hand.names
    )
    sim.view = Views(tensor, sim.hand)
    if spin:
        sim.policy = Policy()
        sim.bind()
    else:
        sim.ids = np.arange(56).reshape(2, 28)
        sim.arms, sim.home, sim.bounds = model["arms"], model["home"], model["bounds"]
        sim.target = sim.home.copy()
        sim.hand.virtual = sim.target
        sim.clock = 0
        if args.task == "double_dice_reorient":
            reset_dice(tensor)
        if args.task == "cube_reorient" and args.arm_mode == "servop":
            # ServoP only samples the reset frame. Load the solver and LSTM
            # runtime before opening the VM stream with its 1 s idle timeout.
            from importlib import import_module

            import_module("torch")
            import_module("kociemba")
        task = catalog[args.task]
        if args.task == "cup_hang" and args.arm_mode == "servop":

            class MountedCup(CupCarry, task):
                pass

            task = MountedCup
        elif args.task == "hammer" and args.arm_mode == "servop":

            class MountedHammer(HammerStroke, task):
                pass

            task = MountedHammer
        elif args.task == "swap_dslr_lens" and args.arm_mode == "servop":

            class MountedLens(task):
                def run(self, s, index):
                    self.target = "85mm" if index else "50mm"
                    yield from super().run(s, index)

                def twist(self, s, angle, label):
                    # Stop before wrist saturation tilts the unlocked lens.
                    yield from super().twist(
                        s, 58 if label == "Unlock" else angle, label
                    )

            task = MountedLens
        sim.task = task(sim)

    return sim


def run_skill(args, src, robot, names, q, model, report):
    scene = src / "scenes" / f"{args.task}.usda"
    initial = dict(zip(names, q[0]))
    stage = robot.physics(src / "models", initial, args.xml, args.task)
    if args.arm_mode == "servop" and args.task in DIRECT_TASKS:
        compliant_pads(stage, robot)
        report["cartesian_waypoints"] = True
        report["compliant_pads"] = True
    tracks = ObjectTracks(scene) if args.output else None
    measured = []
    labels = []
    with attached(stage, args.xml, initial) as (plant, tensor):
        if args.arm_mode == "servop":
            guard = SceneGuard(stage, plant, tensor, args.task)
            plant.payload = Payload(
                robot, list(plant.view.shared_metatype.link_names), args.xml
            )
        sim = bind(args, scene, model, plant, tensor, robot)
        order = [plant.view.shared_metatype.dof_names.index(n) for n in names]
        if args.arm_mode == "servoj":
            low, high, speed = limits(robot, names[:14])
            chains = [Chain(robot, s) for s in ("left", "right")]
        report["skill_passed"] = False
        with (
            connect(
                plant,
                args.state_port,
                args.control_port,
                pool=getattr(args, "pool", None),
                embedded=getattr(args, "embedded", False),
                pool_guest=getattr(args, "pool_guest", False),
            ) as control,
            control.client.servo_stream() as stream,
        ):
            native = getattr(getattr(sim, "task", None), "before_step", None)

            def check():
                guard.check()
                if native:
                    native()

            plant.before_step = check if args.arm_mode == "servop" else native
            start = control.loop.steps
            previous = q[0, :14]
            slow_turn = (
                args.arm_mode == "servop" and args.task == "double_dice_reorient"
            )
            hz = 30 if slow_turn or args.task == "type_text" else 60
            report["command_hz"] = hz
            lead = 3 if args.task == "type_text" else 0

            cartesian = (
                PalmStream(robot, control, stream)
                if args.arm_mode == "servop"
                else None
            )
            stationary = (
                cartesian.measured() if cartesian and args.task == "pen_spin" else None
            )

            def send_joints(command, i):
                nonlocal previous
                if i >= len(q):
                    raise RuntimeError("Skill exceeded planned duration")
                goal = q[min(i + lead, len(q) - 1), :14].copy()
                if command is not None:
                    # Apply the live policy's Cartesian correction to the nominal IK.
                    ref = model["commands"][i]
                    if np.max(abs(command[:, :7] - ref[:, :7])) > 1e-5:
                        old, new = sim.palms(ref), sim.palms(command)
                        for j, chain in enumerate(chains):
                            diff = new[j, :3, 3] - old[j, :3, 3]
                            turn = Rotation.from_matrix(
                                new[j, :3, :3] @ old[j, :3, :3].T
                            ).as_rotvec()
                            if args.task == "double_dice_reorient":
                                _, rot = dice_frame(j)
                                diff, turn = rot.apply(diff), rot.apply(turn)
                            arm = goal[j * 7 : j * 7 + 7]
                            _, jac = chain.evaluate(
                                arm[None], (np.zeros((1, 3)), np.eye(3)[None])
                            )
                            # Bound the correction itself, including motion from the
                            # last ServoJ command. Keep a small damping term near singularities.
                            sl = slice(j * 7, j * 7 + 7)
                            lo = np.maximum(low[sl], previous[sl] - speed[sl] / hz)
                            hi = np.minimum(high[sl], previous[sl] + speed[sl] / hz)
                            arm += lsq_linear(
                                np.vstack([jac[0], 0.01 * np.eye(7)]),
                                np.r_[diff, 0.2 * turn, np.zeros(7)],
                                bounds=(lo - arm, hi - arm),
                                method="bvls",
                            ).x
                if (
                    not np.isfinite(goal).all()
                    or np.any(goal < low - 1e-6)
                    or np.any(goal > high + 1e-6)
                    or np.any(abs(goal - previous) * hz > speed + 1e-6)
                ):
                    raise RuntimeError("Live correction outside arm limits")
                previous = goal
                if not control._wait(
                    control.worker.submit(stream.servo_j, goal, target_group=2)
                ):
                    raise ControlRejected("ServoJ rejected command")

            def advance(label, goal=None, requested=None):
                i = len(labels)
                if cartesian:
                    cartesian.send(goal)
                while (control.loop.steps - start) * plant.dt < (i + 1) / hz:
                    control.loop.tick()
                if cartesian:
                    cartesian.observe(goal, requested)
                sample = plant.view.get_dof_positions()[0, order].copy()
                if not np.isfinite(sample).all():
                    raise RuntimeError("Invalid motor feedback")
                if tracks:
                    sim.show_objects()
                    tracks.record(sim.edits, i)
                measured.append(sample)
                labels.append(label)

            extra = 0
            previous_label = None
            last_goal = last_requested = None

            def step(command, label):
                nonlocal previous_label, last_goal, last_requested, extra
                goal = palms = None
                item = getattr(getattr(sim, "task", None), "target", None)
                if cartesian:
                    # Follow the live policy even when contact changes phase timing.
                    palms = stationary if command is None else sim.palms(command)
                    if args.task == "double_dice_reorient":
                        for side, palm in enumerate(palms):
                            center, rotation = dice_frame(side)
                            palm[:3, 3] = center + rotation.apply(palm[:3, 3] - center)
                            palm[:3, :3] = rotation.as_matrix() @ palm[:3, :3]
                    goal = guard.route(palms, cartesian.measured(), label, item)
                    if label != previous_label and label in GRASPS:
                        if last_goal is None:
                            last_goal, last_requested = goal, palms
                        # Freeze finger targets at the last pre-grasp command.
                        # Only check arms involved in this transition.
                        active = np.any(
                            abs(command[:, 7:] - sim.target[:, 7:]) > 1e-10, axis=1
                        )
                        if not active.any():
                            active[:] = True
                        cartesian.settle(
                            last_goal,
                            active,
                            hz,
                            lambda: advance(
                                "Waiting for palms", last_goal, last_requested
                            ),
                            label,
                            tolerance=(10.0, 4.0)
                            if args.task in BROAD_GRIPS
                            else (6.0, 3.0),
                        )
                    inserting_peg = args.task == "insert_peg" and label == "Inserting"
                    if last_goal is not None and (label in TRANSIT or inserting_peg):
                        # The peg has a fixed grip during insertion. Give the arm
                        # two ServoP cycles per increment to reduce socket impact.
                        # The native contact checks still run every physics step.
                        mm, deg = cartesian.error(last_goal, goal)
                        parts = int(
                            np.ceil(max(mm.max() * hz / 240, deg.max() * hz / 100))
                        )
                        if inserting_peg:
                            parts = max(2, parts)
                        if parts > 12:
                            raise RuntimeError("Discontinuous Cartesian target")
                        for j in range(1, parts):
                            advance(
                                label,
                                interpolate(last_goal, goal, j / parts),
                                interpolate(last_requested, palms, j / parts),
                            )
                            extra += 1
                    last_goal = goal
                    last_requested = palms
                    previous_label = label
                if command is not None:
                    sim.target = command
                    sim.hand.virtual = command
                    targets = (
                        finger_targets(args.task, command, item, palms=palms)
                        if cartesian
                        else command
                    )
                    sim.hand.set_dof_position_targets(targets, plant.instance)
                    sim.clock += 8
                if not cartesian:
                    send_joints(command, len(labels))
                advance(label, goal, palms)
                return label

            if args.task == "pen_spin":
                # PenSpin issues eight 480 Hz steps for each policy command.
                ticks = 0

                def substep(dt):
                    nonlocal ticks
                    ticks += 1
                    if ticks % 8 == 0:
                        step(None, "Spin")

                sim.view.step = substep
            else:
                sim.step = step
            try:
                for phase in sequence(sim, args.task, args.text, tuple(args.faces)):
                    labels[-1] = phase
                report["skill_passed"] = True
            except (ControlRejected, ControllerFault):
                raise
            except RuntimeError as exc:
                report["reason"] = str(exc)
            finally:
                plant.before_step = None
            if cartesian:
                report.update(cartesian.metrics())
        if cartesian:
            report.update(
                **guard.metrics(),
                transit_frames=extra,
                payload_peak_nm=plant.bias_peak,
            )
        report["executed_frames"] = len(labels)
        if tracks and len(labels) > 1:
            save_motion(args.output, tracks, robot, names, measured, labels, report, hz)
