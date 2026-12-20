"""USD playback shared by the GUI and offline validation."""

import numpy as np
from pxr import Usd


class SkillClip:
    def __init__(self, path, scene, rig):
        self.source = Usd.Stage.Open(str(path))
        self.rate = self.source.GetTimeCodesPerSecond()
        self.end = self.source.GetEndTimeCode()
        prim = self.source.GetPrimAtPath("/Skill")
        if not prim or prim.GetAttribute("scene").Get() != scene:
            raise ValueError("Skill recording and active scene differ")
        self.kind = (
            "VM feedback" if prim.GetAttribute("kind").Get() == "run" else "IK preview"
        )
        self.outcome = "Preview finished"
        if self.kind == "VM feedback":
            self.outcome = "VM replay finished"
            if prim.GetAttribute("passed"):
                self.outcome = (
                    "Task passed"
                    if prim.GetAttribute("passed").Get()
                    else "Failed: " + str(prim.GetAttribute("reason").Get())
                )
        self.names = list(prim.GetAttribute("names").Get() or ())
        self.angles = prim.GetAttribute("angles")
        self.phase = prim.GetAttribute("phase")
        self.mount = np.asarray(prim.GetAttribute("mount").Get())
        if (
            len(self.names) != 58
            or set(self.names) != set(rig.robot.joints)
            or not np.isfinite([self.rate, self.end]).all()
            or self.rate <= 0
            or self.end <= 0
            or self.angles.GetNumTimeSamples() != self.end + 1
            or self.mount.shape != (4, 4)
            or not np.allclose(self.mount[2:], rig.robot.base[2:], atol=1e-6, rtol=0)
            or not np.allclose(
                self.mount[:3, :3].T @ self.mount[:3, :3], np.eye(3), atol=1e-6
            )
            or not np.isclose(np.linalg.det(self.mount[:3, :3]), 1.0)
            or not np.isfinite(self.mount).all()
        ):
            raise ValueError("Invalid skill recording or mount")
        self.paths = []

        def collect(p):
            if (
                p.IsPropertyPath()
                and p.HasPrefix("/World")
                and self.source.GetAttributeAtPath(p)
            ):
                self.paths.append(p)

        self.source.GetRootLayer().Traverse("/", collect)
        if not self.paths:
            raise ValueError("Missing object tracks")

    def apply(self, stage, edits, rig, seconds):
        t = min(self.rate * seconds, self.end)
        angles = np.asarray(self.angles.Get(t))
        if angles.shape != (58,) or not np.isfinite(angles).all():
            raise ValueError("Invalid joint sample")
        with Usd.EditContext(stage, edits):
            for path in self.paths:
                src = self.source.GetAttributeAtPath(path)
                dest = stage.GetAttributeAtPath(path)
                if not dest:
                    dest = stage.GetPrimAtPath(path.GetPrimPath()).CreateAttribute(
                        path.name, src.GetTypeName(), custom=False
                    )
                dest.Set(src.Get(t))
        rig.robot.base[:] = self.mount
        rig.write(stage, edits, dict(zip(self.names, angles)))
        return self.phase.Get(t), t >= self.end
