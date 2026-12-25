"""
The chip automation's state, without any window: the chip layout, the calibration, the tilt and the
device selection. chip_auto.py shows it; everything here can be tested without hardware or Tk.

Calibration rules (see ln_gds.py for the maths):
  * a calibration point = a device + the stage position where the fibre was optimized on it (+ an optional
    fibre-height reading there)
  * 3 devices not on one line find out whether the stage's X or Y runs the other way from the layout
    ("mirrored"); that answer is kept (`mirrored`) so later chips can be calibrated with 2 devices
  * 3 height readings not on one line give the chip's tilt (a plane)
  * stage positions only mean something while the K-Cubes keep their counters: points taken with un-homed
    motors are lost when the motors are reconnected or homed for the first time; points taken with homed
    motors are kept (also in the profile file, between sessions)
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

import ln_gds as g

XY = Tuple[float, float]
MAX_SPREAD_UM = 30.0            # run check: warn when the fibre must clear more than this above the lowest device
FAR_FROM_PREDICTION_UM = 100.0  # a new calibration point this far from where the fit expects it: ask first


def short_status(status: str) -> str:
    """A Row result status as one word (map colours, counts)."""
    for key in ("scanned", "saving", "not scanned"):
        if status.startswith(key):
            return key
    return status


@dataclass
class RunPlan:
    devices: List[g.Device]          # in run order
    cabling: List[Optional[Tuple[int, ...]]]   # output fibres the cables must be on at each device (None = any)
    names: List[str]                 # scan file names (prefix + device name)
    targets: List[XY]                # predicted stage positions (no correction; the runner adds it)
    layout_xy: List[XY]
    seeds: List[Tuple[XY, XY]]       # (layout point, stage offset) at the calibration devices
    area: g.Area                     # moves stay inside this (layout coordinates)
    transform: g.Transform


class ChipSession:
    def __init__(self, mirrored: Optional[bool] = None):
        self.layout: Optional[g.Layout] = None
        self.points: List[g.CalPoint] = []
        self.mirrored = mirrored                   # learned stage directions (None = not known yet)
        self.fit: Optional[g.Fit] = None
        self.fit_error = ""
        self.plane: Optional[Tuple[float, float, float]] = None
        self.selected: set = set()                 # indices into layout.devices
        self.current: Optional[int] = None
        self.results: Dict[str, str] = {}          # device name -> short status of its last run

    # ---------------------------------------------------------------- layout --
    def set_layout(self, lay: g.Layout, profile: dict, motors_homed: Optional[bool]) -> List[str]:
        """Use a freshly read layout with what its profile file remembers. Returns messages for the log."""
        msgs: List[str] = []
        same = self.layout is not None and self.layout.path == lay.path
        if profile.get("row_names") and len(profile["row_names"]) == len(lay.lines_y):
            try:
                lay.name_rows(profile["row_names"])
            except ValueError as e:
                msgs.append(f"saved row names not used ({e})")
        old = self.layout
        self.layout = lay
        names = lay.by_name()
        if same and old is not None:
            self.selected = {i for i in self.selected if i < len(lay.devices)}
            if self.current is not None and self.current >= len(lay.devices):
                self.current = None
        else:
            self.points, self.results = [], {}
            dropped = []
            cal = profile.get("calibration", [])
            if cal and profile.get("ref") != g.REF_VERSION:
                msgs.append("the saved calibration points were not restored: they were taken when a device's position "
                            "was its leftmost grating; it is now the input grating (fibre 2). Calibrate again.")
                cal = []
            for d in cal:
                try:
                    p = g.CalPoint.from_json(d)
                except (KeyError, ValueError, TypeError):
                    continue
                if p.device not in names:
                    continue
                if not p.homed or motors_homed is False:
                    dropped.append(p.device)
                    continue
                self.points.append(p)
            if self.points:
                msgs.append(f"calibration from {self.points[-1].when} restored ({len(self.points)} devices, taken "
                            "with homed motors). If the chip was moved on the stage since, clear it and calibrate "
                            "again.")
            if dropped:
                msgs.append(f"earlier calibration points {', '.join(dropped)} not restored: they were taken with "
                            "un-homed motors (or the motors are un-homed now), so those positions are lost")
            sel = set(profile.get("selected", []))
            self.selected = {i for i, d in enumerate(lay.devices) if d.name in sel}
            cur = profile.get("current")
            self.current = next((i for i, d in enumerate(lay.devices) if d.name == cur), None)
        self.refit()
        return msgs

    def profile_extra(self) -> dict:
        lay = self.layout
        return dict(selected=[lay.devices[i].name for i in sorted(self.selected)],
                    current=lay.devices[self.current].name if self.current is not None else None)

    def rename_rows(self, names: Sequence[str]) -> None:
        lay = self.layout
        old = [d.name for d in lay.devices]
        lay.name_rows(names)                       # raises ValueError
        new = {o: d.name for o, d in zip(old, lay.devices)}
        for p in self.points:
            p.device = new.get(p.device, p.device)
        self.results = {new.get(k, k): v for k, v in self.results.items()}
        self.refit()

    def index_of(self, name: str) -> Optional[int]:
        if self.layout is None:
            return None
        return next((i for i, d in enumerate(self.layout.devices) if d.name == name), None)

    @property
    def current_device(self) -> Optional[g.Device]:
        return None if self.layout is None or self.current is None else self.layout.devices[self.current]

    # ----------------------------------------------------------- calibration --
    def far_from_prediction(self, name: str, stage: XY) -> Optional[float]:
        """Distance (um) between `stage` and where the calibration so far puts `name`, when there is a fit from
        at least 2 OTHER devices and it is more than FAR_FROM_PREDICTION_UM; else None."""
        if self.fit is None or len([p for p in self.points if p.device != name]) < 2:
            return None
        i = self.index_of(name)
        exp = self.predict(i)
        d = math.hypot(stage[0] - exp[0], stage[1] - exp[1])
        return d if d > FAR_FROM_PREDICTION_UM else None

    def add_point(self, name: str, stage: XY, z: Optional[float], homed: bool) -> bool:
        """Add (or replace) the calibration point of device `name`. Returns True if it replaced one."""
        replaced = any(p.device == name for p in self.points)
        self.points = [p for p in self.points if p.device != name]
        self.points.append(g.CalPoint(name, stage, z, g.now_text(), homed))
        self.refit()
        return replaced

    def remove_points(self, names: Sequence[str]) -> None:
        self.points = [p for p in self.points if p.device not in set(names)]
        self.refit()

    def clear_points(self) -> None:
        self.points = []
        self.refit()

    def set_height(self, name: str, z: Optional[float]) -> None:
        for p in self.points:
            if p.device == name:
                p.z = z
        self.refit()

    def refit(self) -> Optional[str]:
        """Recompute the fit and the tilt. Returns a message when the stage directions were learned."""
        self.fit, self.fit_error, self.plane = None, "", None
        msg = None
        if self.layout is None:
            return None
        names = self.layout.by_name()
        pts = [p for p in self.points if p.device in names]
        if len(pts) >= 2:
            try:
                self.fit = g.fit_transform([names[p.device].ref for p in pts], [p.stage for p in pts],
                                           [p.device for p in pts], mirrored=self.mirrored)
            except g.CalibrationError as e:
                self.fit_error = str(e)
            if self.fit is not None and self.fit.mirror_found and self.fit.worst <= g.WARN_RESIDUAL_UM:
                if self.mirrored != self.fit.transform.mirrored:
                    msg = (f"stage directions learned: {self.fit.transform.axes_text()} (kept, so later chips can "
                           "be calibrated with 2 devices)")
                self.mirrored = self.fit.transform.mirrored
        zp = [(names[p.device].ref, p.z) for p in pts if p.z is not None]
        if len(zp) >= 3:
            self.plane = g.fit_plane([a for a, _ in zp], [b for _, b in zp])
        return msg

    def residuals(self) -> Dict[str, float]:
        if self.fit is None:
            return {}
        names = self.layout.by_name()
        return dict(zip([p.device for p in self.points if p.device in names], self.fit.residuals))

    def seed_offsets(self) -> List[Tuple[XY, XY]]:
        """(layout point, stage offset) at every calibration device: what the fit misses there."""
        if self.fit is None:
            return []
        names = self.layout.by_name()
        out = []
        for p in self.points:
            if p.device in names:
                ref = names[p.device].ref
                px, py = self.fit.transform.to_stage(ref)
                out.append((ref, (p.stage[0] - px, p.stage[1] - py)))
        return out

    def predict(self, i: int) -> Optional[XY]:
        """Where the fibre should be for device i: the fit, corrected by the nearest calibration device's
        offset (the same correction a run starts from)."""
        if self.fit is None or self.layout is None:
            return None
        d = self.layout.devices[i]
        x, y = self.fit.transform.to_stage(d.ref)
        seeds = self.seed_offsets()
        if seeds:
            _, off = min(seeds, key=lambda s: math.hypot(s[0][0] - d.ref[0], s[0][1] - d.ref[1]))
            x, y = x + off[0], y + off[1]
        return x, y

    def heights_entered(self) -> int:
        return sum(1 for p in self.points if p.z is not None)

    def motors_connected(self, homed: bool) -> bool:
        """Un-homed motors were re-labelled: their old positions are gone. Returns True if points were cleared."""
        if not homed and self.points:
            self.clear_points()
            return True
        return False

    def homing_done(self, were_homed: bool) -> bool:
        """Homing un-homed motors changes the counters. Returns True if points were cleared."""
        if not were_homed and self.points:
            self.clear_points()
            return True
        return False

    # ------------------------------------------------------------- selection --
    def toggle(self, group: Sequence[int]) -> None:
        group = set(group)
        if group and group <= self.selected:
            self.selected -= group
        else:
            self.selected |= group

    def row_of_current(self) -> List[int]:
        d = self.current_device
        if d is None:
            return []
        return [i for i, e in enumerate(self.layout.devices) if e.line == d.line]

    def column_of_current(self) -> List[int]:
        """Same position in every row with as many devices as this one's row (A3 -> A3, B3, C3, ...)."""
        d = self.current_device
        if d is None:
            return []
        lay = self.layout
        n = len(lay.line_devices(d.line))
        return [i for i, e in enumerate(lay.devices) if e.col == d.col and len(lay.line_devices(e.line)) == n]

    def run_order(self, snake: bool, group: bool = True) -> List[g.Device]:
        return self.run_cabling(snake, group)[0]

    def run_cabling(self, snake: bool, group: bool = True) -> Tuple[List[g.Device], List[Optional[Tuple[int, ...]]]]:
        """Run order of the selected devices and the output cabling at each (see ln_gds.cabling_plan)."""
        if self.layout is None:
            return [], []
        return g.cabling_plan([self.layout.devices[i] for i in self.selected], snake, group)

    @staticmethod
    def cable_changes(devs: Sequence[g.Device], cabling: Sequence) -> List[int]:
        """Indices in the run where the output cables must be moved (not the start)."""
        return [i for i in range(1, len(devs)) if cabling[i] != cabling[i - 1]]

    # -------------------------------------------------------------------- run --
    def plan_run(self, prefix: str, margin_um: float, here: XY, snake: bool, group: bool = True) -> RunPlan:
        if self.fit is None:
            raise ValueError("Calibrate the chip first")
        devs, cab = self.run_cabling(snake, group)
        if not devs:
            raise ValueError("Pick the devices to scan first")
        tr = self.fit.transform
        area = g.area_around([d.ref for d in devs] + [tr.to_layout(here)], margin_um)
        return RunPlan(devices=devs, cabling=cab, names=[prefix + d.name for d in devs],
                       targets=[tr.to_stage(d.ref) for d in devs], layout_xy=[d.ref for d in devs],
                       seeds=self.seed_offsets(), area=area, transform=tr)

    @staticmethod
    def sample_info(plan: RunPlan) -> List[dict]:
        """Extra summary-file columns per device: rings, input grating, output fibres, cables at the time."""
        return [dict(device=d.name, gratings=len(d.tips), rings=d.rings, input_grating=d.input_grating,
                     output_fibres="+".join(map(str, d.outputs)) if d.outputs else "",
                     cables_on="+".join(map(str, c)) if c else "")
                for d, c in zip(plan.devices, plan.cabling)]

    def tilt_text(self) -> str:
        if self.plane is None:
            return ""
        a, b, _ = self.plane
        zs = [g.plane_z(self.plane, d.ref) for d in self.layout.devices]
        return (f"Tilt (from {self.heights_entered()} heights): {a * 1000:+.1f} µm per mm along the layout's x, "
                f"{b * 1000:+.1f} µm per mm along y; the device heights differ by up to {max(zs) - min(zs):.0f} µm "
                "across the chip.")

    def height_report(self, devs: Sequence[g.Device], area: g.Area, up: float,
                      fmt_z: Callable[[Optional[float]], str]) -> Tuple[str, bool]:
        """Run confirmation text about the fibre height, and whether it is a warning.
        up = +1 if a bigger height reading means the fibre is higher, -1 if lower."""
        if self.plane is None:
            return ("No tilt check: fibre heights were not entered at 3 calibration devices, so the program cannot "
                    "tell whether the chip is level. The fibre stays at its current height while the stage moves "
                    f"the area drawn on the map ({area.text()} on the layout).", True)
        h = lambda p: up * g.plane_z(self.plane, p)
        lo, hi = g.array_span()                          # the whole fibre array passes over the chip, not only fibre 2
        corners = g.Area(area.x0 + lo, area.y0, area.x1 + hi, area.y1).corners()
        hi_c = max(corners, key=h)
        dev_h = [h(d.ref) for d in devs]
        lo_dev = devs[int(np.argmin(dev_h))]
        hi_dev = devs[int(np.argmax(dev_h))]
        near = min(self.layout.devices, key=lambda d: math.hypot(d.ref[0] - hi_c[0], d.ref[1] - hi_c[1]))
        spread = max(dev_h) - min(dev_h)
        above = h(hi_c) - min(dev_h)
        txt = (f"Tilt map: the highest spot the fibre array passes over is the corner of the run area near {near.name}, "
               f"about {above:.0f} µm above the lowest selected device ({lo_dev.name}); the highest device is "
               f"{hi_dev.name}. Set the fibre at least at its working height for that corner (a reading of about "
               f"{fmt_z(g.plane_z(self.plane, hi_c))}, {'more' if up > 0 else 'less'} for extra clearance). The "
               f"selected devices' heights differ by {spread:.0f} µm, so the lowest ones will sit about that much "
               "further from the fibre than at their own working height.")
        warn = above > MAX_SPREAD_UM
        if warn:
            a, b, _ = self.plane
            txt += (f"\n\nThat is more than {MAX_SPREAD_UM:.0f} µm: level the chip first (it slopes "
                    f"{a * 1000:+.1f} µm/mm along the layout's x and {b * 1000:+.1f} µm/mm along y) or run fewer "
                    "rows at a time.")
        return txt, warn

    def height_change(self, frm_stage: XY, to_layout: XY, up: float) -> Optional[float]:
        """How much higher (um, + = higher) the chip is at `to_layout` than under the fibre now."""
        if self.plane is None or self.fit is None:
            return None
        here = self.fit.transform.to_layout(frm_stage)
        return up * (g.plane_z(self.plane, to_layout) - g.plane_z(self.plane, here))
