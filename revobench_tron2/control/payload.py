"""Gravity feedforward for the difference between the mounted hands and stock tools."""

import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from tron2_sim import NAMES

from revobench_tron2.assembly import local
from revobench_tron2.kinematics import vector


class Payload:
    """Use current link origins and articulated centres of mass, in world metres."""

    def __init__(self, robot, bodies, xml):
        model = ET.parse(xml)
        joints = [robot.joints[n] for n in NAMES[:14]]
        self.axes = np.array([vector(j[3].find("axis"), "xyz") for j in joints])
        self.arms = [bodies.index(j[1]) for j in joints]
        points, ids, weights = [], [], []
        for side, letter in (("left", "L"), ("right", "R")):
            wrist = f"wrist_roll_{letter}_Link"
            gripper = model.find(
                f".//body[@name='{wrist}']/body[@name='grasper_{letter}_Link']"
            )
            if gripper is None or gripper.get("quat", "1 0 0 0") != "1 0 0 0":
                raise ValueError("Expected stock DACH_TRON2A wrist and gripper frames")
            inertial = gripper.find("inertial")
            offsets = [vector(gripper, "pos") + vector(inertial, "pos")]
            links = [bodies.index(wrist)]
            masses = [-float(inertial.get("mass"))]
            for body, parts in robot.parts.items():
                for link, fixed in parts:
                    if not link.get("name").startswith(side + "_"):
                        continue
                    node = link.find("inertial")
                    if node is not None:
                        offsets.append((fixed @ local(node))[:3, 3])
                        links.append(bodies.index(body))
                        masses.append(float(node.find("mass").get("value")))
            if len(masses) < 2:
                raise ValueError(f"Missing {side} tool mass")
            points.append(offsets)
            weights.append(masses)
            ids.append(links)
        self.ids = np.array(ids)
        self.offsets = np.array(points)
        self.mass = np.array(weights)
        self.delta = self.mass.sum(axis=1)

    def torque(self, links):
        rot = Rotation.from_quat(links[:, 3:]).as_matrix()
        com = links[self.ids, :3] + (rot[self.ids] @ self.offsets[..., None])[..., 0]
        shoulder = links[self.arms, :3].reshape(2, 7, 3)
        axes = (rot[self.arms] @ self.axes[..., None]).reshape(2, 7, 3)
        # Sum r cross (+mg z) about each motor axis. The nominal gripper
        # contributes a negative mass because the guest already supports it.
        first = (com * self.mass[..., None]).sum(axis=1)
        r = first[:, None, :] - shoulder * self.delta[:, None, None]
        return (9.81 * (axes[..., 0] * r[..., 1] - axes[..., 1] * r[..., 0])).ravel()
