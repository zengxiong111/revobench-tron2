"""Local avoidance and contact checks for the fixed RevoBench fixtures."""

import numpy as np
from pxr import UsdGeom
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from revobench_tron2.assembly import ROBOT
from revobench_tron2.control.approach import align_pickup
from revobench_tron2.control.cartesian import interpolate


def bounds(stage, path):
    cache = UsdGeom.BBoxCache(0, ["default", "render", "proxy"])
    box = cache.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
    return np.array([box.GetMin(), box.GetMax()])


def clearance(points, box, margin=0.002):
    """Vertical lift to clear the fixture top, including a tracking margin."""
    inside = np.all(
        (points[:, :2] >= box[0, :2] - margin) & (points[:, :2] <= box[1, :2] + margin),
        axis=1,
    )
    return max(0.0, box[1, 2] + margin - points[inside, 2].min(initial=np.inf))


class SceneGuard:
    _post = False
    _grip = None

    def __init__(self, stage, plant, tensor, task):
        self.plant = plant
        self.task = task
        self.adjustment = self.peak = self.contact_time = 0.0
        self.hit = ""
        fixed = ["/Table", "/Stand", "/root/E_body_3"]
        if task == "insert_peg":
            fixed.append("/hole")
        elif task == "insert_pipette":
            fixed.extend(["/glassware", "/Rest0", "/Rest2"])
        self.obstacles = [p for p in fixed if stage.GetPrimAtPath(p)]
        # The left thumb sweeps below the palm as the camera brace closes.
        margin = 0.004 if task == "swap_dslr_lens" else 0.002
        self.boxes = [
            (
                bounds(stage, p),
                0.013 if p == "/Stand" and task != "insert_pipette" else margin,
            )
            for p in self.obstacles
            if p in ("/Table", "/Stand")
        ]
        self.hulls = []
        if not self.obstacles:
            return
        names = list(plant.view.shared_metatype.link_names)
        self.paths = [
            ROBOT + "/" + n
            for n in names
            if n.startswith(("left_", "right_", "wrist_", "elbow_", "proximal_"))
        ]
        self.sensor = tensor.create_rigid_contact_view(
            self.paths, [self.obstacles] * len(self.paths)
        )
        if self.boxes:
            for side in ("left_", "right_"):
                ids, points = [], []
                for i, n in enumerate(names):
                    if not n.startswith(side):
                        continue
                    for mesh in stage.GetPrimAtPath(ROBOT + "/" + n).GetChildren():
                        if mesh.GetName().startswith("collision_"):
                            v = np.asarray(mesh.GetAttribute("points").Get())
                            hull = v[ConvexHull(v).vertices]
                            points.append(hull)
                            ids.extend([i] * len(hull))
                self.hulls.append((np.asarray(ids), np.vstack(points)))

    def route(self, palms, measured, label, item=None):
        goal = palms.copy()
        if self.task == "solve_burr_puzzle" and label in ("Approach", "Approach post"):
            # Both grasps use "Lower" and "Hold clear" for different bars.
            self._post = label == "Approach post"
        align_pickup(self.task, goal, label, item, post=self._post)
        if self.task == "swap_dslr_lens":
            # The policy turns the uncorrected wrist around the measured mount.
            # Carry the grasp in the wrist frame so its pivot follows the lens.
            if label == "Clamp":
                self._grip = np.linalg.inv(palms[1]) @ goal[1]
            elif label in ("Prepare", "Reach 85mm"):
                self._grip = None
            elif self._grip is not None:
                goal[1] = palms[1] @ self._grip
                if label == "Release":
                    self._release_z = palms[1, 2, 3]
                elif label == "Withdraw":
                    t = np.clip((palms[1, 2, 3] - self._release_z) / 0.12, 0, 1)
                    goal[1] = interpolate(goal, palms, t)[1]
        if self.task == "coffee_handle_turn" and label in (
            "Approaching",
            "Returning home",
        ):
            # Arc in front of the housing while passing its right edge.
            u = np.clip((goal[1, 0, 3] - 0.115) / (0.406 - 0.115), 0, 1)
            goal[1, 1, 3] -= 0.10 * np.sin(np.pi * u) ** 2
        if self.task == "coffee_handle_turn" and label in (
            "Aligning",
            "Grasping",
            "Turning handle",
            "Returning handle",
            "Releasing",
            "Withdrawing",
        ):
            # Reorient about the offset handle grip while keeping the right wrist
            # off its yaw stop. Blend in from hover and out on withdrawal.
            hand = palms[1, :3, 3]
            a = (
                np.clip((hand[1] - 0.257) / 0.144, 0, 1)
                if label in ("Aligning", "Withdrawing")
                else 1.0
            )
            r = Rotation.from_rotvec(a * np.array([-0.041, 0.104, -0.095]))
            centre = hand + np.array([-0.065, 0.015, -0.147])
            goal[1, :3, :3] = r.as_matrix() @ goal[1, :3, :3]
            goal[1, :3, 3] = (
                centre + r.apply(hand - centre) + np.array([0.003, -0.009, 0]) * a
            )
        if self.task == "plug_charger" and label in (
            "Lowering hand",
            "Grasping",
            "Lifting",
        ):
            # Blend the left-hand pickup pose into the 87 mm descent. Keep
            # the native socket alignment and the measured object feedback.
            a = np.clip(1 - (goal[0, 2, 3] - 0.959) / 0.087, 0, 1)
            turn = Rotation.from_rotvec(a * np.array([-0.114, -0.090, -0.052]))
            goal[0, :3, :3] = turn.as_matrix() @ goal[0, :3, :3]
            goal[0, :3, 3] += np.array([-0.0116, 0.004, 0.0102]) * a
        if self.task == "dj_turntable" and label.startswith(("Beat", "Cueing")):
            # Restore pad preload after compensating the hand's weight.
            goal[:, 2, 3] -= 0.004
        if self.hulls:
            links = self.plant.view.get_link_transforms()[0]
            rot = Rotation.from_quat(links[:, 3:]).as_matrix()
            for i, (ids, points) in enumerate(self.hulls):
                if goal[i, 2, 3] > max(b[1, 2] for b, _ in self.boxes) + 0.30:
                    continue
                # Project current articulated finger hulls through the requested
                # palm displacement, without moving any simulated rigid bodies.
                delta = goal[i, :3, :3] @ measured[i, :3, :3].T
                trans = (links[:, :3] - measured[i, :3, 3]) @ delta.T + goal[i, :3, 3]
                world = np.einsum("nij,nj->ni", (delta @ rot)[ids], points) + trans[ids]
                lift = max(clearance(world, b, margin) for b, margin in self.boxes)
                if lift > 0.035:
                    raise RuntimeError("Unsafe finger path below fixture surface")
                goal[i, 2, 3] += lift
        self.adjustment = max(
            self.adjustment,
            float(np.linalg.norm(goal[:, :3, 3] - palms[:, :3, 3], axis=1).max()),
        )
        return goal

    def check(self):
        if not self.obstacles:
            return
        forces = np.linalg.norm(
            self.sensor.get_contact_force_matrix(self.plant.dt), axis=-1
        )
        peak = float(forces.max())
        if not np.isfinite(peak):
            raise RuntimeError("Invalid scene contact force")
        if peak > self.peak:
            i, j = np.unravel_index(forces.argmax(), forces.shape)
            self.hit = self.paths[i] + " " + self.obstacles[j]
            self.peak = peak
        self.contact_time = self.contact_time + self.plant.dt if peak > 8 else 0.0
        if self.contact_time >= 0.012:
            raise RuntimeError("Sustained fixture collision: " + self.hit)

    def metrics(self):
        return {
            "clearance_mm": 1000 * self.adjustment,
            "scene_peak_n": self.peak,
            "scene_contact": self.hit,
        }
