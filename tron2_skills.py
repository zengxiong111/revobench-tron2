"""Execute the pinned native policies to obtain measured reference motion and task checks."""

import random
import sys
from types import ModuleType

import numpy as np
from pxr import Sdf, Usd

from revobench_plant import finger_names


def controllers():
    # This isolated headless process needs only the visual root constant from
    # contact.py. The full RevoSim dashboard is loaded by the GUI process.
    import omni.kit.app

    omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate(
        "omni.ui", True
    )
    module = ModuleType("revobench.contact")
    module.ROBOT = "/World/Robot/Model"
    sys.modules.setdefault(module.__name__, module)
    try:
        from revobench.skills import CONTROLLERS

        return CONTROLLERS
    finally:
        if sys.modules.get(module.__name__) is module:
            del sys.modules[module.__name__]


def sequence(sim, name, text, faces):
    if name == "pen_spin":
        for phase, drive, count in (("Forward", 0.95, 240), ("Brake", 0.0, 36)):
            for _ in range(count):
                if not sim.step(drive):
                    raise RuntimeError("Pen lost")
                if sim.tick - sim.last_motion_tick > 150:
                    raise RuntimeError("Pen stalled")
                yield phase
        return
    if name == "type_text":
        sim.task.text = text
    if name == "double_dice_reorient":
        sim.task.faces = faces
    for index in range(len(sim.task.actions)):
        if name == "cube_reorient" and index == 0:
            yield from sim.task.reset(*sim.task.examples[0])
        else:
            yield from sim.task.run(sim, index)


class ObjectTracks:
    """Copy native scene edits to a sparse animation layer, including late key presses."""

    def __init__(self, scene):
        self.source = Usd.Stage.Open(str(scene))
        self.layer = Sdf.Layer.CreateAnonymous("tracks.usda")
        self.paths = set()

    def record(self, edits, frame):
        def sample(path):
            if not path.IsPropertyPath():
                return
            spec = edits.GetAttributeAtPath(path)
            if not spec or not spec.HasDefaultValue():
                return
            if path not in self.paths:
                self.paths.add(path)
                Sdf.CreatePrimInLayer(self.layer, path.GetPrimPath())
                Sdf.CopySpec(edits, path, self.layer, path)
                if frame:
                    initial = self.source.GetAttributeAtPath(path)
                    if initial and initial.Get() is not None:
                        self.layer.SetTimeSample(path, frame - 1, initial.Get())
            if path.name != "xformOpOrder":
                self.layer.SetTimeSample(path, frame, spec.default)

        with Sdf.ChangeBlock():
            edits.Traverse("/", sample)


def reference(src, name, text="Revo", faces=(2, 5), tracks=None, model=None):
    catalog = controllers()
    from revobench.penspin import PenSpin
    from revobench.physics import Manipulation

    random.seed(0)
    np.random.seed(0)
    scene = src / "scenes" / f"{name}.usda"
    layer = Usd.Stage.CreateInMemory()
    layer.GetRootLayer().subLayerPaths = [str(scene)]
    edits = layer.GetSessionLayer()
    layer.SetEditTarget(edits)
    spin = name == "pen_spin"
    sim = (
        PenSpin(layer, edits)
        if spin
        else Manipulation(layer, edits, name, catalog[name])
    )
    try:
        if model is not None and not spin:
            model.update(home=sim.home, bounds=sim.bounds, arms=sim.arms, commands=[])
        sides = ("right",) if spin else ("left", "right")
        palms = [sim.meta.link_names.index(s + "_hand_base_link") for s in sides]
        fingers = np.array(
            [[sim.meta.dof_names.index(n) for n in finger_names(s)] for s in sides]
        )
        poses = []
        positions = []
        labels = []
        for phase in sequence(sim, name, text, faces):
            if model is not None and not spin:
                model["commands"].append(sim.target.copy())
            poses.append(sim.hand.get_link_transforms()[0, palms].copy())
            positions.append(sim.hand.get_dof_positions()[0, fingers].copy())
            if tracks is not None:
                sim.show_objects()
                tracks.record(edits, len(labels))
            labels.append(phase)
        return {
            "palms": np.array(poses),
            "fingers": np.array(positions),
            "labels": np.array(labels),
        }
    finally:
        sim.close()


def rotate_dice(layer):
    from pxr import Gf
    from scipy.spatial.transform import Rotation

    from tron2_motion import dice_frame

    for i, suffix in enumerate(("a", "b")):
        center, rot = dice_frame(i)
        path = f"/World/Objects/die_{suffix}.xformOp:"
        for t in layer.ListTimeSamplesForPath(path + "translate"):
            p = layer.QueryTimeSample(path + "translate", t)
            r = layer.QueryTimeSample(path + "orient", t)
            pos = center + rot.apply(np.asarray(p) - center)
            x, y, z, w = (
                (rot * Rotation.from_quat([*r.GetImaginary(), r.GetReal()]))
                .as_quat()
                .tolist()
            )
            layer.SetTimeSample(path + "translate", t, Gf.Vec3d(*pos.tolist()))
            layer.SetTimeSample(path + "orient", t, Gf.Quatf(w, x, y, z))


def save_motion(path, tracks, robot, names, q, labels, report, hz=60):
    """Compact skill clip for the matching native scene and TRON2 rig."""
    from pxr import Gf, Vt

    layer = tracks.layer
    stage = Usd.Stage.Open(layer)
    prim = stage.DefinePrim("/Skill", "Scope")
    prim.CreateAttribute("scene", Sdf.ValueTypeNames.String).Set(report["task"])
    prim.CreateAttribute("kind", Sdf.ValueTypeNames.Token).Set(report["mode"])
    if report["mode"] == "run":
        prim.CreateAttribute("passed", Sdf.ValueTypeNames.Bool).Set(
            report["skill_passed"]
        )
        prim.CreateAttribute("reason", Sdf.ValueTypeNames.String).Set(
            report.get("reason", "")
        )
    prim.CreateAttribute("mount", Sdf.ValueTypeNames.Matrix4d).Set(
        Gf.Matrix4d(robot.base.tolist())
    )
    prim.CreateAttribute("names", Sdf.ValueTypeNames.TokenArray).Set(names)
    joints = prim.CreateAttribute("angles", Sdf.ValueTypeNames.DoubleArray)
    phase = prim.CreateAttribute("phase", Sdf.ValueTypeNames.String)
    for i, angles in enumerate(q):
        joints.Set(
            Vt.DoubleArray.FromNumpy(np.ascontiguousarray(angles, dtype=float)), i
        )
        if not i or labels[i] != labels[i - 1]:
            phase.Set(str(labels[i]), i)
    stage.SetTimeCodesPerSecond(hz)
    stage.SetFramesPerSecond(hz)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(len(q) - 1)
    if not layer.Export(str(path)):
        raise OSError(path)


def execute_skill(args, src):
    from check_carton_ik import table_height
    from tron2_motion import plan

    scene = src / "scenes" / f"{args.task}.usda"
    tracks = ObjectTracks(scene) if args.output and args.mode == "skill" else None
    model = {} if args.mode == "run" else None
    ref = reference(src, args.task, args.text, tuple(args.faces), tracks, model)
    robot, names, q, report = plan(
        args.description, table_height(src / "models"), args.task, ref
    )
    report.update(mode=args.mode, reference_passed=True)
    if not report["ik_passed"]:
        return report
    if args.mode == "skill":
        if tracks:
            if args.task == "double_dice_reorient":
                rotate_dice(tracks.layer)
            save_motion(args.output, tracks, robot, names, q, ref["labels"], report)
    else:
        from tron2_live import run_skill

        run_skill(args, src, robot, names, q, model, report)
    return report
