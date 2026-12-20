"""Offline checks for the trajectory and GUI clip interfaces."""

import os
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import numpy as np
from pxr import Gf, Usd, UsdGeom
from scipy.spatial.transform import Rotation
from tron2_sim import NAMES

from revobench_tron2.assembly import Assembly, mounts
from revobench_tron2.control.approach import STARTS
from revobench_tron2.control.plant import finger_names
from revobench_tron2.gui.clip import SkillClip
from revobench_tron2.kinematics import transform
from revobench_tron2.skills.live import Hands, Views
from revobench_tron2.skills.motion import MOUNTS, Chain, dice_frame, plan
from revobench_tron2.skills.reference import ObjectTracks, rotate_dice, save_motion


class SkillChecks(unittest.TestCase):
    def test_contact_paths_and_timestep(self):
        hand = SimpleNamespace(
            links={"left_hand_base_link": "wrist"}, plant=SimpleNamespace(dt=0.001)
        )

        def create(paths, filters):
            self.assertEqual(paths, ["/die_a"])
            self.assertEqual(filters, [["/TRON2/wrist", "/Table"]])
            return SimpleNamespace(get_contact_force_matrix=lambda step: 1 / step)

        views = Views(
            SimpleNamespace(
                create_rigid_body_view=None,
                create_articulation_view=None,
                create_rigid_contact_view=create,
            ),
            hand,
        )
        contact = views.create_rigid_contact_view(
            ["/die_a"], [["/revotron_bimanual/left_hand_base_link", "/Table"]]
        )
        self.assertEqual(contact.get_contact_force_matrix(1 / 480), 1000)

    def test_dice_and_clip(self):
        with TemporaryDirectory() as folder:
            scene = Path(folder) / "scene.usda"
            stage = Usd.Stage.CreateNew(str(scene))
            for suffix in "ab":
                die = UsdGeom.Xform.Define(stage, "/World/Objects/die_" + suffix)
                die.AddTranslateOp().Set((0, 0, 1))
                die.AddOrientOp().Set(Gf.Quatf(1))
            stage.GetRootLayer().Save()
            tracks = ObjectTracks(scene)
            edits = stage.GetSessionLayer()
            stage.SetEditTarget(edits)
            for i in range(3):
                for suffix in "ab":
                    die = stage.GetPrimAtPath("/World/Objects/die_" + suffix)
                    die.GetAttribute("xformOp:translate").Set(Gf.Vec3d(0.1 * i, 0, 1))
                    die.GetAttribute("xformOp:orient").Set(Gf.Quatf(1))
                tracks.record(edits, i)
            rotate_dice(tracks.layer)
            names = list(NAMES) + [
                n for s in ("left", "right") for n in finger_names(s)
            ]
            robot = SimpleNamespace(base=np.eye(4), joints=names)
            rig = SimpleNamespace(
                robot=robot, write=lambda stage, edits, q: setattr(robot, "q", q)
            )
            dest = Path(folder) / "clip.usdc"
            task = "double_dice_reorient"
            save_motion(
                dest,
                tracks,
                robot,
                names,
                np.tile(np.arange(3)[:, None], (1, 58)),
                ["Turn", "Turn", "Hold"],
                {"task": task, "mode": "skill"},
            )
            with self.assertRaises(ValueError):
                SkillClip(dest, "hammer", rig)
            clip = SkillClip(dest, task, rig)
            self.assertEqual(clip.apply(stage, edits, rig, 1 / 60), ("Turn", False))
            self.assertEqual(robot.q[names[-1]], 1)
            for i, suffix in enumerate("ab"):
                center, r = dice_frame(i)
                np.testing.assert_allclose(r.apply([0, 0, 1]), [0, 0, 1])
                position = (
                    stage.GetPrimAtPath("/World/Objects/die_" + suffix)
                    .GetAttribute("xformOp:translate")
                    .Get()
                )
                np.testing.assert_allclose(
                    position, center + r.apply([0.1, 0, 1] - center)
                )
            self.assertEqual(clip.apply(stage, edits, rig, 1), ("Hold", True))
            robot.base[2, 3] = 0.3
            with self.assertRaises(ValueError):
                SkillClip(dest, task, rig)


@unittest.skipUnless(os.getenv("BENCH") and os.getenv("TRON"), "Set BENCH and TRON")
class AssetChecks(unittest.TestCase):
    def setUp(self):
        self.description = Path(os.environ["TRON"])
        self.robot = Assembly(
            self.description,
            transform([0, -0.08, 1.2725], Rotation.from_euler("z", 90, degrees=True)),
        )

    def test_catalog(self):
        scenes = Path(os.environ["BENCH"]) / "src/revobench/scenes"
        self.assertEqual(
            set(MOUNTS), {p.stem for p in scenes.glob("*.usda")} - {"lift_carton"}
        )
        self.assertEqual(len(MOUNTS), 31)

    def test_live_and_planned_palm_frames_match_assembly(self):
        arms = np.array([-0.6, 0.7, -0.6, -1.55, 0, 0, 0] * 2)
        poses = self.robot.fk(dict(zip(NAMES, arms)))
        meta = SimpleNamespace(
            link_names=list(poses), dof_names=list(self.robot.joints)
        )
        frames = np.array(
            [
                [
                    np.r_[p[:3, 3], Rotation.from_matrix(p[:3, :3]).as_quat()]
                    for p in poses.values()
                ]
            ]
        )
        view = SimpleNamespace(
            get_link_transforms=lambda: frames,
            get_dof_limits=lambda: np.zeros((1, 58, 2)),
            shared_metatype=meta,
            get_material_properties=None,
            set_material_properties=None,
        )
        fingers = np.array(
            [
                meta.dof_names.index(n)
                for s in ("left", "right")
                for n in finger_names(s)
            ]
        )
        hands = Hands(SimpleNamespace(view=view, fingers=fingers), self.robot, False)
        for i, side in enumerate(("left", "right")):
            name = side + "_hand_base_link"
            body, offset = mounts(self.robot)[name]
            palm = poses[body] @ offset
            live = hands.get_link_transforms()[0, list(hands.links).index(name)]
            np.testing.assert_allclose(
                transform(live[:3], Rotation.from_quat(live[3:])), palm, atol=1e-8
            )
            error, _ = Chain(self.robot, side).evaluate(
                arms[None, 7 * i : 7 * i + 7], (palm[None, :3, 3], palm[None, :3, :3])
            )
            np.testing.assert_allclose(error, 0, atol=1e-8)

    def test_servop_starts_reproduce_both_home_palms(self):
        # Default world-space RevoBench home poses, xyzw quaternions.
        palms = np.array(
            [
                [
                    [-0.40624, 0.3607, 1.09774, -0.66676, 0.12774, 0.22052, 0.70034],
                    [0.40627, 0.36069, 1.09776, -0.12591, 0.66706, 0.7002, 0.22113],
                ]
            ]
        )
        sample = {"palms": palms, "fingers": np.zeros((1, 2, 21))}
        for task in STARTS:
            with self.subTest(task=task):
                robot, _, q, result = plan(
                    self.description, 0.8225, task, sample, initial_only=True
                )
                self.assertAlmostEqual(robot.base[2, 3], 1.2725)
                self.assertEqual(q.shape, (1, 58))
                self.assertLess(result["initial_palm_mm"], 0.01)
                self.assertLess(result["initial_palm_deg"], 0.01)

    def test_infeasible_path_rejected_without_height_change(self):
        data = {
            "palms": np.tile([4.0, 4.0, 1.0, 0.0, 0.0, 0.0, 1.0], (8, 2, 1)),
            "fingers": np.zeros((8, 2, 21)),
        }
        robot, _, q, result = plan(self.description, 0.8225, "hammer", data)
        self.assertFalse(result["ik_passed"])
        self.assertAlmostEqual(robot.base[2, 3], 1.2725)
        self.assertEqual(q.shape, (8, 58))
