"""Build a RevoBench overlay and an independent physics layer from the same URDF."""

import json
import xml.etree.ElementTree as ET
from collections import defaultdict

import numpy as np
import trimesh
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt
from pxr import UsdPhysics as P
from scipy.spatial.transform import Rotation

from revobench_tron2.kinematics import origin, transform, vector

ROBOT = "/TRON2"


def quaternion(matrix):
    x, y, z, w = Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist()
    return Gf.Quatf(w, x, y, z)


def xyz(matrix):
    return Gf.Vec3f(*matrix[:3, 3].tolist())


def local(node):
    o = node.find("origin")
    if o is None:
        return np.eye(4)
    return transform(
        np.fromstring(o.get("xyz", "0 0 0"), sep=" "),
        Rotation.from_euler("xyz", np.fromstring(o.get("rpy", "0 0 0"), sep=" ")),
    )


def set_pose(prim, matrix):
    prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(*matrix[:3, 3].tolist()))
    prim.GetAttribute("xformOp:orient").Set(quaternion(matrix))


def mesh_data(node, assets):
    shape = node.find("geometry")[0]
    if shape.tag == "box":
        mesh = trimesh.creation.box(vector(shape, "size"))
    elif shape.tag == "cylinder":
        mesh = trimesh.creation.cylinder(
            float(shape.get("radius")), float(shape.get("length"))
        )
    else:
        filename = assets / shape.get("filename")
        if filename.suffix == ".dae":
            filename = filename.with_suffix(".mujoco.stl")
        mesh = trimesh.load_mesh(filename, process=False)
        if shape.get("scale"):
            mesh.vertices *= vector(shape, "scale")
    return mesh


def mass_properties(parts):
    items = []
    for link, relative in parts:
        inertial = link.find("inertial")
        if inertial is None:
            continue
        m = float(inertial.find("mass").get("value"))
        t = relative @ local(inertial)
        a = inertial.find("inertia")
        inertia = np.array(
            [
                [float(a.get("i" + "".join(sorted((i, j))))) for j in "xyz"]
                for i in "xyz"
            ]
        )
        items.append((m, t[:3, 3], t[:3, :3] @ inertia @ t[:3, :3].T))
    mass = sum(m for m, _, _ in items)
    center = sum(m * p for m, p, _ in items) / mass
    total = np.zeros((3, 3))
    for m, p, inertia in items:
        d = p - center
        total += inertia + m * ((d @ d) * np.eye(3) - np.outer(d, d))
    diag, basis = np.linalg.eigh(total)
    if np.linalg.det(basis) < 0:
        basis[:, 0] *= -1
    if np.any(diag <= 0):
        raise ValueError("URDF inertia is not positive definite")
    return mass, center, diag, basis


def mounts(assembly):
    return {
        link.get("name"): (body, rel)
        for body, parts in assembly.parts.items()
        for link, rel in parts
    }


class Assembly:
    """Collapse fixed links without changing joint origins, masses or mesh placement."""

    def __init__(self, description, base):
        self.assets = description / "assets"
        robot = ET.parse(self.assets / "assembly.urdf")
        self.colors = {
            m.get("name"): vector(m.find("color"), "rgba")[:3]
            for m in robot.findall("material")
        }
        self.pace = json.loads(
            (self.assets / "training/revo3_pace_sysid.json").read_text()
        )["parameters"]["joints"]
        self.parts = defaultdict(list)
        self.joints = {}
        self.base = base
        self._base_to_root = np.linalg.inv(
            origin(robot.find("joint[@name='world_to_base']"))
        )
        links = {l.get("name"): l for l in robot.findall("link")}
        children = defaultdict(list)
        for j in robot.findall("joint"):
            children[j.find("parent").get("link")].append(j)

        def visit(name, body, relative):
            self.parts[body].append((links[name], relative))
            for j in children[name]:
                child = j.find("child").get("link")
                fixed = relative @ origin(j)
                if j.get("type") == "fixed":
                    visit(child, body, fixed)
                else:
                    self.joints[j.get("name")] = (body, child, fixed, j)
                    visit(child, child, np.eye(4))

        visit("base_Link", "base_Link", np.eye(4))
        if len(self.joints) != 58:
            raise ValueError("The bilateral 58-DOF assembly.urdf is required")

    @property
    def root(self):
        return self.base @ self._base_to_root

    def fk(self, q):
        poses = {"base_Link": self.base}
        for name, (parent, child, fixed, joint) in self.joints.items():
            axis = vector(joint.find("axis"), "xyz")
            rot = Rotation.from_rotvec(axis * q.get(name, 0.0))
            poses[child] = poses[parent] @ fixed @ transform([0, 0, 0], rot)
        return poses

    def geometry(self, stage, body, kind, material=None):
        idx = 0
        for link, relative in self.parts[body]:
            for node in link.findall(kind):
                mesh = mesh_data(node, self.assets)
                mat = relative @ local(node)
                points = np.asarray(mesh.vertices) @ mat[:3, :3].T + mat[:3, 3]
                if not np.isfinite(points).all() or not len(points):
                    raise ValueError(f"Invalid geometry on {body}")
                geom = UsdGeom.Mesh.Define(stage, f"{ROBOT}/{body}/{kind}_{idx}")
                idx += 1
                geom.CreatePointsAttr(
                    Vt.Vec3fArray.FromNumpy(points.astype(np.float32))
                )
                geom.CreateFaceVertexCountsAttr(
                    Vt.IntArray.FromNumpy(np.full(len(mesh.faces), 3, np.int32))
                )
                geom.CreateFaceVertexIndicesAttr(
                    Vt.IntArray.FromNumpy(mesh.faces.flatten().astype(np.int32))
                )
                geom.CreateSubdivisionSchemeAttr("none")
                geom.CreateExtentAttr(
                    [Gf.Vec3f(*a.tolist()) for a in (points.min(0), points.max(0))]
                )
                if kind == "collision":
                    P.CollisionAPI.Apply(geom.GetPrim())
                    P.MeshCollisionAPI.Apply(geom.GetPrim()).CreateApproximationAttr(
                        "convexHull"
                    )
                    UsdShade.MaterialBindingAPI.Apply(geom.GetPrim()).Bind(
                        material, materialPurpose="physics"
                    )
                    geom.CreateVisibilityAttr("invisible")
                else:
                    m = node.find("material")
                    color = [0.55, 0.57, 0.62]
                    if m is not None:
                        color = self.colors.get(m.get("name"), color)
                        if m.find("color") is not None:
                            color = vector(m.find("color"), "rgba")[:3]
                    geom.CreateDisplayColorAttr([Gf.Vec3f(*map(float, color))])

    def bodies(self, stage, q, physical=False):
        UsdGeom.Xform.Define(stage, ROBOT)
        if physical:
            material = UsdShade.Material.Define(stage, "/Grip")
            surface = P.MaterialAPI.Apply(material.GetPrim())
            surface.CreateStaticFrictionAttr(1.2)
            surface.CreateDynamicFrictionAttr(1.0)
        for body, pose in self.fk(q).items():
            xf = UsdGeom.Xform.Define(stage, ROBOT + "/" + body)
            xf.AddTranslateOp()
            xf.AddOrientOp()
            prim = xf.GetPrim()
            set_pose(prim, pose)
            if not physical:
                self.geometry(stage, body, "visual")
                continue
            P.RigidBodyAPI.Apply(prim)
            if body.startswith(("left_", "right_", "wrist_", "elbow_", "proximal_")):
                prim.AddAppliedSchema("PhysxContactReportAPI")
                prim.CreateAttribute(
                    "physxContactReport:threshold",
                    Sdf.ValueTypeNames.Float,
                    custom=False,
                ).Set(0.0)
            mass, center, diag, basis = mass_properties(self.parts[body])
            m = P.MassAPI.Apply(prim)
            m.CreateMassAttr(mass)
            m.CreateCenterOfMassAttr(Gf.Vec3f(*center.tolist()))
            m.CreateDiagonalInertiaAttr(Gf.Vec3f(*diag.tolist()))
            m.CreatePrincipalAxesAttr(quaternion(basis))
            self.geometry(stage, body, "collision", material)

    def physics(self, models, q, xml, task="lift_carton"):
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageUpAxis(stage, "Z")
        UsdGeom.SetStageMetersPerUnit(stage, 1)
        stage.GetRootLayer().subLayerPaths = [
            str((models / f"{task}_physics.usdc").resolve())
        ]
        # PenSpin embeds its original robot in the object layer.
        original = stage.GetPrimAtPath("/revotron_bimanual")
        if original:
            original.SetActive(False)
        # Retain RevoBench's original solver settings and use the motor timestep.
        src = Sdf.Layer.FindOrOpen(str(models / "revotron_physics.usdc"))
        Sdf.CopySpec(src, "/Physics", stage.GetRootLayer(), "/Physics")
        stage.GetPrimAtPath("/Physics").GetAttribute(
            "physxScene:timeStepsPerSecond"
        ).Set(1000)
        self.bodies(stage, q, True)
        root = P.FixedJoint.Define(stage, ROBOT + "/root_joint")
        root.CreateBody1Rel().SetTargets([ROBOT + "/base_Link"])
        root.CreateLocalPos0Attr(xyz(self.base))
        root.CreateLocalRot0Attr(quaternion(self.base))
        P.ArticulationRootAPI.Apply(root.GetPrim())
        motors = {
            m.get("name"): m
            for m in ET.parse(xml).findall(".//body/joint")
            if m.get("name")
        }
        for name, (parent, child, fixed, node) in self.joints.items():
            joint = P.RevoluteJoint.Define(stage, f"{ROBOT}/joints/{name}")
            joint.CreateBody0Rel().SetTargets([f"{ROBOT}/{parent}"])
            joint.CreateBody1Rel().SetTargets([f"{ROBOT}/{child}"])
            joint.CreateAxisAttr("Z")
            axis = vector(node.find("axis"), "xyz")
            rot, _ = Rotation.align_vectors(axis[None, :], np.array([[0.0, 0.0, 1.0]]))
            frame = transform([0, 0, 0], rot)
            joint.CreateLocalPos0Attr(xyz(fixed))
            joint.CreateLocalRot0Attr(quaternion(fixed @ frame))
            joint.CreateLocalRot1Attr(quaternion(frame))
            limit = node.find("limit")
            joint.CreateLowerLimitAttr(float(np.degrees(float(limit.get("lower")))))
            joint.CreateUpperLimitAttr(float(np.degrees(float(limit.get("upper")))))
            prim = joint.GetPrim()
            # PhysxSchema is available inside Isaac Sim. Plain USD can also author the layer.
            prim.AddAppliedSchema("PhysxJointAPI")
            if name in motors:
                armature = float(motors[name].get("armature"))
            else:
                profile = self.pace[name.replace("left_", "right_")]
                armature = profile["armature"]
                drive = P.DriveAPI.Apply(prim, "angular")
                drive.CreateTypeAttr("force")
                drive.CreateStiffnessAttr(profile["kp"] * np.pi / 180)
                drive.CreateDampingAttr(profile["kd"] * np.pi / 180)
                drive.CreateMaxForceAttr(profile["effort_limit"])
                drive.CreateTargetPositionAttr(float(np.degrees(q[name])))
            prim.CreateAttribute(
                "physxJoint:armature", Sdf.ValueTypeNames.Float, custom=False
            ).Set(armature)
        return stage

    def overlay(self, scene, q):
        stage = Usd.Stage.CreateInMemory()
        stage.GetRootLayer().subLayerPaths = [str(scene.resolve())]
        UsdGeom.SetStageUpAxis(stage, "Z")
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        original = stage.GetPrimAtPath("/World/Robot")
        if not original:
            raise ValueError("Expected a RevoBench studio scene")
        original.SetActive(False)
        self.bodies(stage, q)
        return stage
