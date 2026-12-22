"""Offline checks for the carton criteria and pinned USD scenes."""

import os
import unittest
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics
from scipy.spatial.transform import Rotation
from tron2_sim import NAMES

from revobench_tron2.assembly import ROBOT, Assembly, mass_properties
from revobench_tron2.kinematics import table_height, transform
from revobench_tron2.skills.carton import assess, poses


class TransferChecks(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.scene = Path(folder.name) / "test.usda"
        stage = Usd.Stage.CreateNew(str(self.scene))
        goal = UsdGeom.Xform.Define(stage, "/World/CartonGoal")
        goal.AddTranslateOp().Set((0, 0, 0.8225))
        goal.AddRotateZOp().Set(0)
        stage.GetRootLayer().Save()
        self.pose = np.tile([0.0, 0.0, 0.8225, 0.0, 0.0, 0.0, 1.0], (602, 1))
        self.pose[120:150, 2] = 0.94
        self.force = np.zeros((602, 2))
        self.force[120:150] = 0.31

    def score(self):
        return assess(
            self.scene,
            [(i, None, p, f) for i, (p, f) in enumerate(zip(self.pose, self.force))],
        )

    def test_minimum_bilateral_support(self):
        self.assertTrue(self.score()["transfer_passed"])
        self.force[120, 0] = 0.3
        self.assertFalse(self.score()["transfer_passed"])

    def test_footprint(self):
        self.pose[481:, 1] = 0.024
        self.assertFalse(self.score()["placed"])

    def test_drift_and_contact(self):
        self.pose[-1, 0] = 0.004
        self.assertFalse(self.score()["stable"])
        self.pose[-1, 0] = 0
        self.force[-1, 1] = 0.05
        self.assertFalse(self.score()["stable"])


@unittest.skipUnless(
    os.getenv("BENCH") and os.getenv("TRON"), "Set BENCH and TRON to test pinned assets"
)
class StudioChecks(unittest.TestCase):
    def test_all_scenes(self):
        src = Path(os.environ["BENCH"]).resolve() / "src/revobench"
        scenes = sorted((src / "scenes").glob("*.usda"))
        self.assertEqual(len(scenes), 32)
        table = table_height(src / "models")
        base = transform(
            [0, -0.08, table + 0.45], Rotation.from_euler("z", 90, degrees=True)
        )
        robot = Assembly(Path(os.environ["TRON"]), base)
        self.assertEqual(len(robot.parts), 59)
        self.assertAlmostEqual(robot.root[2, 3], 0.07215, places=5)
        overlay = robot.overlay(scenes[0], poses(src, None))
        for scene in scenes:
            with self.subTest(scene=scene.name):
                overlay.GetRootLayer().subLayerPaths = [str(scene)]
                self.assertFalse(overlay.GetPrimAtPath("/World/Robot").IsActive())
                self.assertTrue(overlay.GetPrimAtPath("/World/Table/Model").IsActive())
                self.assertTrue(
                    overlay.GetPrimAtPath("/TRON2/left_index_DIP_Link/visual_0")
                )
                self.assertTrue(
                    overlay.GetPrimAtPath("/TRON2/right_index_DIP_Link/visual_0")
                )
                z = (
                    overlay.GetPrimAtPath("/TRON2/base_Link")
                    .GetAttribute("xformOp:translate")
                    .Get()[2]
                )
                self.assertAlmostEqual(z - table, 0.45, places=6)

    def test_physics_preserves_urdf_inertia_and_pace_drives(self):
        src = Path(os.environ["BENCH"]).resolve() / "src/revobench"
        table = table_height(src / "models")
        base = transform(
            [0, -0.08, table + 0.45], Rotation.from_euler("z", 90, degrees=True)
        )
        robot = Assembly(Path(os.environ["TRON"]), base)
        # Armature values for the VM channels are irrelevant to the finger drives.
        motors = "".join(f'<joint name="{n}" armature="0"/>' for n in NAMES)
        stage = robot.physics(
            src / "models",
            poses(src, None),
            StringIO(f"<mujoco><body>{motors}</body></mujoco>"),
        )
        root = UsdPhysics.FixedJoint.Get(stage, ROBOT + "/root_joint")
        self.assertEqual(
            [str(p) for p in root.GetBody1Rel().GetTargets()], [ROBOT + "/base_Link"]
        )
        self.assertAlmostEqual(root.GetLocalPos0Attr().Get()[2] - table, 0.45, places=6)
        for body, parts in robot.parts.items():
            with self.subTest(body=body):
                mass, center, diag, axes = mass_properties(parts)
                api = UsdPhysics.MassAPI(stage.GetPrimAtPath(f"{ROBOT}/{body}"))
                q = api.GetPrincipalAxesAttr().Get()
                rotation = Rotation.from_quat(
                    [*q.GetImaginary(), q.GetReal()]
                ).as_matrix()
                np.testing.assert_allclose(api.GetMassAttr().Get(), mass, rtol=1e-7)
                np.testing.assert_allclose(
                    api.GetCenterOfMassAttr().Get(), center, atol=1e-7
                )
                np.testing.assert_array_equal(
                    api.GetDiagonalInertiaAttr().Get(), diag.astype(np.float32)
                )
                # USD stores axes in a single-precision unit quaternion.
                np.testing.assert_allclose(
                    rotation, axes, rtol=0, atol=np.finfo(np.float32).eps
                )
        fingers = set(robot.joints) - set(NAMES)
        self.assertEqual(len(fingers), 42)
        for name in fingers:
            with self.subTest(joint=name):
                joint = stage.GetPrimAtPath(f"{ROBOT}/joints/{name}")
                drive = UsdPhysics.DriveAPI.Get(joint, "angular")
                pace = robot.pace[name.replace("left_", "right_")]
                np.testing.assert_allclose(
                    [
                        drive.GetStiffnessAttr().Get(),
                        drive.GetDampingAttr().Get(),
                        drive.GetMaxForceAttr().Get(),
                        joint.GetAttribute("physxJoint:armature").Get(),
                    ],
                    [
                        np.radians(pace["kp"]),
                        np.radians(pace["kd"]),
                        pace["effort_limit"],
                        pace["armature"],
                    ],
                    rtol=1e-7,
                )

    def test_gui_replay_takeover_and_camera_frames(self):
        from pxr import UsdGeom

        from revobench_tron2.assembly import mounts
        from revobench_tron2.gui.jog import Rig

        src = Path(os.environ["BENCH"]).resolve() / "src/revobench"
        rig = Rig(src, Path(os.environ["TRON"]), -0.08)
        links = mounts(rig.robot)
        poses_before = {}
        for q in [rig.home, rig.grip]:
            world = rig.robot.fk(q)
            recovered = rig.angles(world)
            np.testing.assert_allclose(
                [recovered[k] for k in q], list(q.values()), atol=1e-6
            )
            rig.write(rig.layer, rig.layer.GetRootLayer(), q)
            cache = UsdGeom.XformCache()
            for key in ("head", "left", "right"):
                prefix = key if key == "head" else key + "_wrist"
                body, local = links[prefix + "_camera_color_optical_frame"]
                expected = world[body] @ local
                camera = rig.layer.GetPrimAtPath(f"/TRON2/{body}/cam_{key}")
                actual = np.array(cache.GetLocalToWorldTransform(camera)).T
                np.testing.assert_allclose(
                    actual @ np.diag([1.0, -1.0, -1.0, 1.0]), expected, atol=1e-6
                )
                if key in poses_before:
                    self.assertEqual(
                        np.allclose(actual, poses_before[key]), key == "head"
                    )
                poses_before[key] = actual
