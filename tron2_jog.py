"""TRON2 manual controls for the native RevoBench viewer."""

import xml.etree.ElementTree as ET

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom
from scipy.spatial.transform import Rotation

from check_carton_ik import (
    arm_model,
    palm_goal,
    read_touch,
    solve,
    table_height,
    transform,
    vector,
)
from tron2_task import poses
from tron2_usd import ROBOT, Assembly, local, mesh_data, set_pose

AXES = ("X", "Y", "Z", "Rx", "Ry", "Rz")
FLEX = ("Thumb", "Index", "Middle", "Ring", "Little")
SIDES = ("left", "right")


def mounts(assembly):
    return {
        link.get("name"): (body, rel)
        for body, parts in assembly.parts.items()
        for link, rel in parts
    }


def add_sensors(stage, assembly):
    """Mount optical frames on their moving bodies, including the fixed palms."""
    links = mounts(assembly)
    for side in SIDES:
        name = side + "_hand_base_link"
        body, offset = links[name]
        palm = UsdGeom.Xform.Define(stage, f"{ROBOT}/{body}/{name}")
        palm.AddTransformOp().Set(Gf.Matrix4d(offset.T.tolist()))
    for key in ("head", *SIDES):
        prefix = "head" if key == "head" else key + "_wrist"
        body, offset = links[prefix + "_camera_color_optical_frame"]
        camera = UsdGeom.Camera.Define(stage, f"{ROBOT}/{body}/cam_{key}")
        # Optical frame +Z forward, +Y down. USD looks down -Z, +Y up.
        pose = offset @ np.diag([1.0, -1.0, -1.0, 1.0])
        camera.AddTransformOp().Set(Gf.Matrix4d(pose.T.tolist()))
        camera.CreateClippingRangeAttr(Gf.Vec2f(0.01, 20.0))
        camera.CreateHorizontalApertureAttr(24.0)
        camera.CreateVerticalApertureAttr(18.0 if key == "head" else 24.0)
        camera.CreateFocalLengthAttr(12.0 if key == "head" else 10.0)


def collision_models(assembly):
    """Use the original FCL sweep with models assembled from TRON2 collision meshes."""
    import fcl

    models = {}
    boxes = []
    for body, parts in assembly.parts.items():
        meshes = []
        for link, offset in parts:
            for node in link.findall("collision"):
                mesh = mesh_data(node, assembly.assets)
                mesh.apply_transform(offset @ local(node))
                meshes.append(mesh)
        if not meshes:
            continue
        points = np.vstack([mesh.vertices for mesh in meshes])
        faces = np.vstack(
            [
                mesh.faces + offset
                for mesh, offset in zip(
                    meshes, np.cumsum([0] + [len(m.vertices) for m in meshes[:-1]])
                )
            ]
        )
        model = fcl.BVHModel()
        model.beginModel(len(faces), len(points))
        model.addSubModel(points * 1000, faces)
        model.endModel()
        models[body] = model
        boxes.append([points.min(axis=0), points.max(axis=0)])
    low, high = np.array(boxes).transpose(1, 0, 2)
    adjacent = {frozenset((p, c)) for p, c, _, _ in assembly.joints.values()}
    return models, adjacent, (low + high) / 2, (high - low) / 2


def collision_guard(models, world, moving):
    import fcl
    from revobench.self_collision import SelfCollision

    # SelfCollision.__init__ hardcodes the original robot's mesh loader.
    class Guard(SelfCollision):
        def __init__(self):
            shapes, adjacent, self.centers, self.sizes = models
            names = list(shapes)
            self.objects = [fcl.CollisionObject(m) for m in shapes.values()]
            self.poses = np.array([world[n] for n in names])
            self.ids = [names.index(n) for n in moving if n in shapes]
            self.a, self.b = np.array(
                [
                    (i, j)
                    for i, j in zip(*np.triu_indices(len(names), 1))
                    if (i in self.ids or j in self.ids)
                    and frozenset((names[i], names[j])) not in adjacent
                ]
            ).T
            self.overlaps = self.hits()

    return Guard()


class Rig:
    def __init__(self, src, description, base_y):
        base = transform(
            [0, base_y, table_height(src / "models") + 0.45],
            Rotation.from_euler("z", 90, degrees=True),
        )
        self.robot = Assembly(description, base)
        self.default_base = base.copy()
        urdf = ET.parse(description / "assets/assembly.urdf")
        self.arms = {s: arm_model(urdf, s, base) for s in SIDES}
        self.home = poses(src, None)
        self.home["head_pitch_Joint"] = 0.87
        self.grip = self.home.copy()
        ref = Usd.Stage.Open(str(src / "models/revotron_physics.usdc"))
        for side, row in zip(SIDES, read_touch(src / "carton.py")):
            fk, bounds, names = self.arms[side]
            goal = palm_goal(ref.GetPrimAtPath("/revotron_bimanual"), side, row)
            goal[:3, 3] += [0.004 if side == "left" else -0.004, 0.012, 0.0]
            angles, mm, deg = solve(fk, bounds, goal, side)
            if mm > 0.1 or deg > 0.01:
                raise ValueError("Unreachable carton grip at this base position")
            self.grip.update(zip(names, angles))
            from revobench_plant import finger_names

            self.grip.update(zip(finger_names(side), row[7:]))
            # Start clear of the box, facing the work area.
            goal[:3, 3] += [-0.065 if side == "left" else 0.065, 0, 0.045]
            opened, mm, deg = solve(fk, bounds, goal, side, previous=angles)
            if mm <= 0.1 and deg <= 0.01:
                self.home.update(zip(names, opened))
        self.q = self.home.copy()
        self.models = None
        self.layer = Usd.Stage.CreateInMemory()
        self.robot.bodies(self.layer, self.home)
        add_sensors(self.layer, self.robot)
        self.layer.OverridePrim("/World/Robot").SetActive(False)

    def write(self, stage, edits, q):
        self.draw(stage, edits, self.robot.fk(q))
        self.q = q.copy()

    def draw(self, stage, edits, world):
        prims = [
            (stage.GetPrimAtPath(f"{ROBOT}/{name}"), pose)
            for name, pose in world.items()
        ]
        with Usd.EditContext(stage, edits), Sdf.ChangeBlock():
            for prim, pose in prims:
                set_pose(prim, pose)

    def begin_drag(self, stage, edits, side, key):
        q0 = self.q.copy()
        if key in AXES:
            fk, bounds, names = self.arms[side]
            initial = np.array([q0[n] for n in names])
            palm = fk(initial)
            axis = np.eye(3)[AXES.index(key) % 3]

            def update(offset, q):
                goal = palm.copy()
                if key in AXES[:3]:
                    goal[:3, 3] += axis * offset / 1000
                else:
                    goal[:3, :3] = (
                        Rotation.from_rotvec(axis * np.radians(offset)).as_matrix()
                        @ palm[:3, :3]
                    )
                solution, mm, deg = solve(
                    fk, bounds, goal, side, previous=np.array([q[n] for n in names])
                )
                if mm > 0.1 or deg > 0.01:
                    return False
                q.update(zip(names, solution))
                return True
        else:
            names = [f"{side}_{key.lower()}_{j}_joint" for j in ("MCP", "PIP", "DIP")]

            def update(offset, q):
                for name in names:
                    limit = self.robot.joints[name][3].find("limit")
                    q[name] = np.clip(
                        q0[name] + np.radians(offset),
                        max(0.0, float(limit.get("lower"))),
                        float(limit.get("upper")),
                    )
                return True

        if self.models is None:
            self.models = collision_models(self.robot)
        moving = []
        for name, (parent, child, _, _) in self.robot.joints.items():
            if name in names or parent in moving:
                moving.append(child)
        guard = collision_guard(self.models, self.robot.fk(q0), moving)
        tracked = [n for n in moving if n in self.models[0]]
        previous = 0.0

        def apply(value):
            nonlocal previous
            if not np.isfinite(value) or abs(value) > (
                1200 if key in AXES[:3] else 180
            ):
                return False
            q = self.q.copy()

            def candidate(offset):
                if not update(offset, q):
                    return None
                world = self.robot.fk(q)
                return np.array([world[n] for n in tracked])

            step = 3 if key in AXES[:3] else 1
            count = max(1, int(np.ceil(abs(value - previous) / step)))
            if (
                guard.sweep(candidate, np.linspace(previous, value, count + 1)[1:])
                is None
            ):
                return False
            self.write(stage, edits, q)
            previous = value
            return True

        return apply

    def angles(self, world):
        """Recover actual joint angles when a user takes over during replay."""
        q = {}
        for name, (parent, child, fixed, node) in self.robot.joints.items():
            rot = (world[parent] @ fixed)[:3, :3].T @ world[child][:3, :3]
            q[name] = float(
                Rotation.from_matrix(rot).as_rotvec() @ vector(node.find("axis"), "xyz")
            )
        return q
