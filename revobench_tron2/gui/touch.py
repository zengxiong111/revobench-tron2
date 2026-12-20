"""Reuse RevoBench MT calibration on the corresponding TRON2 Revo3 link frames."""

from omni import ui
from pxr import Usd
from revobench.contact import Contact
from revobench.tactile import Touch, pressure_panel

from revobench_tron2.assembly import ROBOT


def contact(stage, src):
    # Hand() checks its reference rubber mesh and computes the middle-finger
    # offset from RevoBench's authored MT visual. Only the calibration comes
    # from that stage. All live poses and target meshes come from the GUI stage.
    reference = Usd.Stage.Open(str(src / "scenes/lift_carton.usda"))
    sensor = Contact(reference)

    def live(prim):
        name = prim.GetName()
        path = f"{ROBOT}/{name}"
        if name.endswith("_hand_base_link"):
            path = f"{ROBOT}/wrist_roll_{name[0].upper()}_Link/{name}"
        result = stage.GetPrimAtPath(path)
        if not result:
            raise ValueError(f"Missing TRON2 sensor frame {path}")
        return result

    for hand in sensor.hands.values():
        hand.pads = {
            name: (live(dip), offset, mesh)
            for name, (dip, offset, mesh) in hand.pads.items()
        }
        hand.pressure.links = [live(p) for p in hand.pressure.links]
    return sensor


class TronTouch(Touch):
    def __init__(self, stage, src):
        self.src = src
        super().__init__(stage)

    def update(self):
        if self.sensor is None:
            self.sensor = contact(self.stage, self.src)
            with self.pressure_frame, ui.VStack(spacing=4):
                self.show_pressure = pressure_panel(self.sensor.hands)
        super().update()
