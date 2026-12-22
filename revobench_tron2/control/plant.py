"""TRON2 motor plant for one RevoBench CPU PhysX tensor articulation."""

import xml.etree.ElementTree as ET
from contextlib import contextmanager

import numpy as np
from tron2_sim import NAMES, JointState


def finger_names(side):
    for finger in ("thumb", "index", "middle", "ring", "little"):
        base = ("CMP", "CMR") if finger == "thumb" else ("MPR",)
        for joint in (*base, "MCP", "PIP", "DIP"):
            yield f"{side}_{finger}_{joint}_joint"


def dach_motor_limits(xml):
    """Reject a floating DAM or incomplete model before Kit or QEMU startup."""
    try:
        root = ET.parse(xml)
    except ET.ParseError as exc:
        raise ValueError(f"Invalid TRON2 model XML: {exc}") from exc
    motors = root.findall("actuator/motor")
    if len(motors) != len(NAMES) or {m.get("joint") for m in motors} != set(NAMES):
        raise ValueError(
            "Use the fixed DACH_TRON2A robot.xml (16 motors), not the mobile DAM model"
        )
    bounds = {m.get("joint"): m.get("ctrlrange", "").split() for m in motors}
    try:
        limits = np.asarray([bounds[n] for n in NAMES], dtype=float)
    except ValueError as exc:
        raise ValueError("Invalid motor limits") from exc
    if (
        limits.shape != (16, 2)
        or not np.isfinite(limits).all()
        or (limits[:, 0] >= limits[:, 1]).any()
    ):
        raise ValueError("Invalid motor limits")
    return limits


class RevoBenchPlant:
    """Own simulation stepping while attached. The caller provides a ready 58-DOF view."""

    dt = 0.001

    def __init__(self, view, simulation, xml, before_step=None):
        names = list(view.shared_metatype.dof_names)
        fingers = [name for side in ("left", "right") for name in finger_names(side)]
        if len(names) != 58 or set(names) != set(NAMES).union(fingers):
            raise ValueError(
                "Expected both TRON2 arms, pitch/yaw head and 42 Revo3 joints"
            )
        if view.get_dof_positions().shape != (1, 58):
            raise ValueError("Expected one CPU articulation")
        self.view, self.sim, self.before_step = view, simulation, before_step
        self.motor = np.array([names.index(n) for n in NAMES])
        self.fingers = np.array([names.index(n) for n in fingers])
        self.instance = np.zeros(1, dtype=np.int32)
        self.limits = dach_motor_limits(xml)
        self.payload = None
        self.bias = np.zeros(16)
        self.bias_peak = 0.0
        self.next_update = 0.0
        self.time = 0.0
        self.effort = np.zeros(16)
        self.acceleration = np.zeros(16)
        # Only the VM controls the 16 motor channels. Retain each finger's drive.
        for attr in ("stiffnesses", "dampings"):
            gains = getattr(view, "get_dof_" + attr)().copy()
            gains[0, self.motor] = 0
            getattr(view, "set_dof_" + attr)(gains, self.instance)

    def reset(self, *, initial=None):
        """Accept a new lease only on a newly constructed, unstepped scene.

        attached() creates the robot and objects at the task-specific reset pose.
        Rewinding only the robot on a used stage would retain object contacts.
        """
        if self.time != 0:
            raise RuntimeError("Each RevoBench episode requires a fresh PhysX stage")

        if initial is not None:
            initial.validate(self.joint_limits)
            state = self.state()
            initial.check_readback(state)
            if np.max(np.abs(state.velocities)) > 1e-6:
                raise ValueError("Expected stationary TRON2 motors at activation")

    def set_initial_state(self, initial):
        # The object and finger poses belong to this exact starting arm pose.
        self.reset(initial=initial)

    def set_fingers(self, targets):
        targets = np.asarray(targets, dtype=float)
        if targets.shape != (2, 21) or not np.isfinite(targets).all():
            raise ValueError("Expected 2 x 21 finger angles")
        q = targets.ravel()
        lo, hi = self.view.get_dof_limits()[0, self.fingers].T
        if (q < lo - 1e-6).any() or (q > hi + 1e-6).any():
            raise ValueError("Finger target outside TRON2-Revo3 limits")
        values = self.view.get_dof_position_targets().copy()
        values[0, self.fingers] = q
        self.view.set_dof_position_targets(values, self.instance)

    def state(self):
        return JointState(
            self.view.get_dof_positions()[0, self.motor],
            self.view.get_dof_velocities()[0, self.motor],
            self.acceleration,
            self.effort,
        )

    def read_state(self):
        return self.state()

    def check_contacts(self):
        # Contact views report the previous substep. At reset the only available
        # impulses are from attaching the stage, before setting the starting pose.
        if self.before_step is not None and self.time > 0:
            self.before_step()

    def write_effort(self, effort, external=0):
        self.old_velocity = self.view.get_dof_velocities()[0, self.motor].astype(float)
        forces = self.view.get_dof_actuation_forces().copy()
        if self.payload is not None:
            if self.time >= self.next_update:
                self.bias[:14] = self.payload.torque(self.view.get_link_transforms()[0])
                self.bias_peak = max(self.bias_peak, float(np.max(np.abs(self.bias))))
                self.next_update = self.time + 0.004
            effort = np.clip(effort + self.bias, *self.limits.T)
        forces[0, self.motor] = effort + external
        self.view.set_dof_actuation_forces(forces, self.instance)
        self.effort = effort.copy()

    def advance(self):
        self.sim.simulate(self.dt, self.time)
        self.sim.fetch_results()
        self.time += self.dt
        self.acceleration = (
            self.view.get_dof_velocities()[0, self.motor] - self.old_velocity
        ) / self.dt

    def step(self, effort, external):
        self.check_contacts()
        self.write_effort(effort, external)
        self.advance()


def reset_spec(q, limits):
    """Preserve the authored doubles at limits that round outward in PhysX."""
    from tron2_sim import ResetSpec

    motors = np.array([q[name] for name in NAMES], dtype=float)
    bounded = np.clip(motors, *limits.T)
    # Only canonicalize limits indistinguishable to the float32 articulation.
    if np.array_equal(motors.astype(np.float32), bounded.astype(np.float32)):
        motors = bounded
    spec = ResetSpec(tuple(motors[:14]), head_q=tuple(motors[14:]))
    spec.validate(limits)
    return spec


@contextmanager
def attached(stage, xml, q):
    """Attach one independent PhysX stage and release it on every exit."""
    import omni.physx
    from omni.physics import tensors
    from pxr import UsdUtils

    from revobench_tron2.assembly import ROBOT

    sim = omni.physx.get_physx_simulation_interface()
    if sim.get_attached_stage():
        raise RuntimeError("A PhysX stage is already running")
    sid = UsdUtils.StageCache.Get().Insert(stage)
    try:
        sim.attach_stage(sid.ToLongInt())
        sim.simulate(0.001, 0)
        sim.fetch_results()
        tensor = tensors.create_simulation_view("numpy", sid.ToLongInt())
        view = tensor.create_articulation_view(ROBOT + "/root_joint")
        plant = RevoBenchPlant(view, sim, xml)
        initial = np.array(
            [[q[n] for n in view.shared_metatype.dof_names]], dtype=np.float32
        )
        view.set_dof_positions(initial, plant.instance)
        view.set_dof_velocities(np.zeros_like(initial), plant.instance)
        view.set_dof_position_targets(initial, plant.instance)
        from tron2_sim.reset import arm_limits

        plant.joint_limits, plant.velocity_limits = arm_limits(
            view.get_dof_limits()[0, plant.motor], xml
        )
        plant.initial = reset_spec(q, plant.joint_limits)
        yield plant, tensor
    finally:
        if sim.get_attached_stage() == sid.ToLongInt():
            sim.detach_stage()
        UsdUtils.StageCache.Get().Erase(sid)


def compliant_pads(stage, robot):
    """Match RevoBench rubber compliance on the ten distal pads only."""
    from pxr import PhysxSchema, UsdPhysics, UsdShade

    from revobench_tron2.assembly import ROBOT

    mat = UsdShade.Material.Define(stage, "/FingertipRubber")
    surface = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    surface.CreateStaticFrictionAttr(1.2)
    surface.CreateDynamicFrictionAttr(1.0)
    pad = PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim())
    pad.CreateCompliantContactStiffnessAttr(280.0)
    pad.CreateCompliantContactDampingAttr(20.0)
    for body in fingertip_shapes(robot):
        prim = stage.GetPrimAtPath(f"{ROBOT}/{body}")
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, materialPurpose="physics")


def fingertip_shapes(robot):
    """Enumerate collision prims in the same order as Assembly.geometry."""
    for side in ("left", "right"):
        for digit in ("thumb", "index", "middle", "ring", "little"):
            body = f"{side}_{digit}_DIP_Link"
            meshes = [
                m for link, _ in robot.parts[body] for m in link.findall("collision")
            ]
            indices = [
                i
                for i, m in enumerate(meshes)
                if "rubber" in m.find("geometry/mesh").get("filename").lower()
            ]
            if len(indices) != 1:
                raise ValueError(f"Expected one rubber collision shape on {body}")
            yield f"{body}/collision_{indices[0]}"
