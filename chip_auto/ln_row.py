"""
Row automation: optimize -> bias -> scan -> unbias -> move on, for every sample in a row.

Started with the fibre on the first sample (e.g. A0). For each sample:
  1. (after the first) move `step_um` along the row from where the last GOOD sample was optimized
     (so the small corrections the optimizer makes carry over to the next sample)
  2. measure the power. Below `damaged_below_w` (100 nW): look +/-`look_around_um` around it once;
     if the power still never reaches 100 nW the sample is DAMAGED: no scan, but its name is used up
     (A2 damaged -> the next sample is still saved as A3)
  3. optimize (the Optimize tab's scan-and-fit, moves <= 2 um; it ends within 5 % of the best power it
     measured on this sample, going back to a better remembered spot if needed)
  4. bias: switch the bias channel on at `bias_from_v` and step up to `bias_to_v` until the target
     reading is inside its band: `bias_target` "power" = the power meter in [target_lo_w, target_hi_w]
     (0.5-1 uW), or "voltage" = detector `target_detector`'s input on the DLC pro in
     [target_lo_v, target_hi_v] (what the scan will record). If the band falls between two steps the
     voltage is refined to 10 mV. If no voltage reaches the band, the closest one is used and the
     sample is flagged (or skipped, if `skip_if_out_of_range`).
  5. laser scan (Laser scan tab range / speed): the sweep itself
  6. the target (power or detector voltage) read again (at the laser's set wavelength) to show whether
     it stayed in the band
  7. bias back to 0 V
  8. the recording is downloaded from the laser and saved as <name>.csv (TOPAS "Export data" format,
     with the detector column(s) chosen in `save_detectors`). With `overlap_save` (default) this runs
     in the background while the row already moves to the next sample and optimizes it; that sample's
     sweep (and, when biasing to a detector voltage, its bias) waits until the download is done,
     because they need the laser. Writing the file can go on during the next sweep. A Stop lets the
     scans already recorded finish saving.
The bias is also put back to 0 V before the first sample and whenever the run ends (done, Stop, error).
A summary (row_<first>-<last>_<date>.csv) is written to the scan folder, also after a Stop or error.

Chip runs (Chip tab, positions from a GDS layout): `targets` gives every sample's predicted stage position.
The row then moves to every sample, the first one too, and corrects each prediction by the offset the
optimizer found on the NEAREST device already done (layout distance; the calibration devices count too, via
`seed_offsets`), so a small calibration error is not repeated. With RowIO.plan_path every move goes through
that planner (the Chip tab's safe area: a move that would leave it stops the run before it starts moving).

Hardware is reached through RowIO, so the same code runs on the real setup or in --sim.
"""
from __future__ import annotations

import csv
import statistics
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

XY = Tuple[float, float]

import ln_hardware as hw
import ln_optimizer as opt

STATUS_WAITING = "waiting"
BIAS_TARGETS = ("power", "voltage")       # what the bias search aims for: power meter or detector input

# ln_optimizer.py from 2026-11-14 on has a position memory and absolute moves (axes_io); older ones take relative
# moves. Both work: everything the newer one adds is used only if it is there.
NEW_OPTIMIZER = hasattr(opt, "axes_io") and hasattr(opt, "PositionMemory")


def optimizer_io(axes: Dict[str, hw.Axis], read_power: Callable[[], float], log: Callable[[str], None],
                 report: Callable[[dict], None], abort: threading.Event,
                 after_move: Optional[Callable[[], None]] = None, memory=None):
    """OptimizerIO for whichever ln_optimizer.py is installed."""
    if NEW_OPTIMIZER:
        return opt.axes_io(axes, read_power, log, report, abort, after_move=after_move, memory=memory)

    def move_by(dx: float, dy: float) -> None:              # older optimizer: relative moves
        if dx:
            axes["X"].move_by_um(dx, abort)
        if dy:
            axes["Y"].move_by_um(dy, abort)
        if after_move is not None:
            after_move()
    return opt.OptimizerIO(move_by, read_power, log, report, abort)


@dataclass
class RowConfig:
    names: List[str]                      # one scan name per sample, e.g. A0 ... A8
    step_um: float                        # distance between samples
    axis: str                             # "X" or "Y"
    sign: int                             # +1 / -1 (the stage direction of "next sample")
    save_dir: Path
    scan_begin_nm: float = 1510.0
    scan_end_nm: float = 1630.0
    scan_speed_nm_s: float = 12.0
    damaged_below_w: float = 100e-9
    look_around_um: float = 5.0
    bias_channel: str = "CH1"
    bias_limit_a: float = 0.05
    bias_from_v: float = 3.80
    bias_to_v: float = 4.10
    bias_step_v: float = 0.02
    bias_settle_s: float = 0.5
    target_lo_w: float = 0.5e-6
    target_hi_w: float = 1.0e-6
    skip_if_out_of_range: bool = False
    readings: int = 5                     # median of this many readings for every power / voltage check
    bias_target: str = "power"            # "power" (power meter) or "voltage" (detector input, see below)
    target_detector: int = 1              # voltage mode: detector 1 (Fine In 1) or 2 (Fine In 2)
    target_lo_v: float = 1.0              # voltage mode: band for that detector's input (V)
    target_hi_v: float = 2.0
    detector_gap_s: float = 0.05          # voltage mode: time between the readings of one check
    save_detectors: Tuple[int, ...] = (1, 2)   # detector columns written to each <name>.csv
    overlap_save: bool = True             # download + save in the background while the next sample is optimized
    # chip runs (positions from a layout); None = a plain row (step_um along axis)
    targets: Optional[List[XY]] = None    # predicted stage position of every sample (um)
    layout_xy: Optional[List[XY]] = None  # the same samples on the layout (for "nearest device done")
    seed_offsets: List[Tuple[XY, XY]] = field(default_factory=list)   # (layout point, stage offset) known before
    summary_prefix: str = "row"
    sample_info: Optional[List[dict]] = None   # extra summary columns per sample (chip runs: rings, fibres, ...)

    @property
    def by_targets(self) -> bool:
        return self.targets is not None

    def check(self) -> None:
        if not self.names:
            raise ValueError("No samples in the row")
        if self.sample_info is not None and len(self.sample_info) != len(self.names):
            raise ValueError("sample_info needs one entry per sample")
        if self.by_targets:
            if len(self.targets) != len(self.names) or (self.layout_xy is not None
                                                        and len(self.layout_xy) != len(self.names)):
                raise ValueError("Every sample needs one target position")
        else:
            if self.axis not in ("X", "Y") or self.sign not in (1, -1):
                raise ValueError("Row direction must be X or Y, + or -")
            if not 0 < self.step_um <= 5000:
                raise ValueError("Distance between samples must be between 0 and 5000 µm")
        if not 0 <= self.bias_from_v <= self.bias_to_v <= hw.SUPPLY_MAX_V:
            raise ValueError(f"Bias range must go up, within 0-{hw.SUPPLY_MAX_V:g} V")
        if not 0.01 <= self.bias_step_v <= 1.0:
            raise ValueError("Bias step must be between 0.01 and 1 V")
        if self.bias_target not in BIAS_TARGETS:
            raise ValueError(f"Bias target must be one of {', '.join(BIAS_TARGETS)}")
        if self.bias_target == "power" and not 0 < self.target_lo_w < self.target_hi_w:
            raise ValueError("Target power range: the lower end must be below the upper end")
        if self.bias_target == "voltage":
            if self.target_detector not in (1, 2):
                raise ValueError("Target detector must be 1 or 2")
            if not 0 <= self.target_lo_v < self.target_hi_v:
                raise ValueError("Target detector voltage: the lower end must be below the upper end")

    @property
    def by_voltage(self) -> bool:
        return self.bias_target == "voltage"

    def band(self) -> Tuple[float, float]:
        """The target band in the target's own unit (W or V)."""
        return (self.target_lo_v, self.target_hi_v) if self.by_voltage else (self.target_lo_w, self.target_hi_w)

    def fmt(self, value: Optional[float]) -> str:
        """A target reading as text: power (nW / uW) or detector voltage."""
        if value is None:
            return "-"
        return f"{value:.3f} V" if self.by_voltage else opt.fmt_w(value)

    def band_text(self) -> str:
        lo, hi = self.band()
        if self.by_voltage:
            return f"detector {self.target_detector} at {lo:.3f}-{hi:.3f} V"
        return f"{opt.fmt_w(lo)}-{opt.fmt_w(hi)}"


@dataclass
class SampleResult:
    index: int
    name: str
    status: str = STATUS_WAITING
    start_w: Optional[float] = None       # power right after arriving
    opt_w: Optional[float] = None         # after optimizing (bias 0 V)
    bias_v: Optional[float] = None
    biased_w: Optional[float] = None      # with the bias on, before the scan (power mode)
    after_w: Optional[float] = None       # with the bias on, after the scan (power mode)
    biased_det_v: Optional[float] = None  # voltage mode: the target detector with the bias on, before the scan
    after_det_v: Optional[float] = None   # voltage mode: the same after the scan
    x_um: Optional[float] = None
    y_um: Optional[float] = None
    target: Optional[XY] = None           # chip runs: where the row moved to (prediction + correction)
    file: str = ""
    note: str = ""
    opt_note: str = ""                    # what the optimizer's final check found

    @property
    def scanned(self) -> bool:
        return self.status.startswith("scanned")


@dataclass
class RowIO:
    axes: Dict[str, hw.Axis]
    supply: hw.BiasSupply
    scanner: hw.Scanner
    read_power: Callable[[], float]                    # fresh reading in W (also feeds the display)
    pause_monitor: Callable[[], None]
    resume_monitor: Callable[[], None]
    make_opt_config: Callable[[], opt.OptimizerConfig]
    log: Callable[[str], None]
    status: Callable[[int, float, str], None]          # (sample index, fraction of this sample done, text)
    on_result: Callable[[SampleResult], None]
    push_positions: Callable[[], None]
    abort: threading.Event
    opt_report: Callable[[dict], None] = lambda d: None
    on_optimized: Callable[[SampleResult, "opt.OptimizerResult"], None] = lambda r, res: None
    on_scan_saved: Callable[[SampleResult, Path, "hw.ScanResult"], None] = lambda r, path, res: None   # Q fit ...
    read_detector: Optional[Callable[[int], float]] = None   # voltage mode: fresh reading of detector k (V)
    # chip runs: (from, to) -> [(axis order "XY"/"YX", waypoint), ...]; raises if the move is not allowed
    plan_path: Optional[Callable[[XY, XY], List[Tuple[str, XY]]]] = None
    # called before moving to sample i (bias at 0 V); may wait for the user (e.g. to move the output cables)
    # and may raise hw.Aborted
    before_sample: Optional[Callable[[int, "SampleResult"], None]] = None


def fmt_w(w: Optional[float]) -> str:
    return "-" if w is None else opt.fmt_w(w)


class RowRunner:
    def __init__(self, cfg: RowConfig, io: RowIO):
        cfg.check()
        if cfg.by_voltage and io.read_detector is None:
            raise ValueError("Biasing to a detector voltage needs the laser (detector inputs) connected")
        self.cfg, self.io = cfg, io
        self.results = [SampleResult(i, n) for i, n in enumerate(cfg.names)]
        self.summary_path: Optional[Path] = None
        self._quiet = lambda m: None
        self._lash_um: Optional[float] = None    # backlash allowance an earlier sample needed (kept for the rest)
        self._saver: Optional[_Saver] = None
        self.waited_s = 0.0                      # time the row waited for earlier downloads (for the log)

    # ----------------------------------------------------------- helpers --
    def _check(self) -> None:
        if self.io.abort.is_set():
            raise hw.Aborted("row stopped by user")

    def _wait(self, s: float) -> None:
        if s > 0 and self.io.abort.wait(s):
            raise hw.Aborted("row stopped by user")

    def _pos(self) -> Tuple[float, float]:
        return self.io.axes["X"].position_um(), self.io.axes["Y"].position_um()

    def _wait_laser(self, i: int, name: str, why: str) -> None:
        """Wait until the laser's recorder has been read out (needed before a sweep or a detector reading).
        A failed background save stops the row here."""
        sv = self._saver
        if sv is None:
            return
        job = sv.last
        if job is not None and not job.downloaded.is_set():
            t0 = time.monotonic()
            self.io.status(i, 0.5, f"{name}: waiting for {job.r.name}'s download to finish before {why}")
            self.io.log(f"Row: {name}: waiting for {job.r.name}'s download before {why}")
            while not job.downloaded.wait(0.1):
                self._check()
            self.waited_s += time.monotonic() - t0
        sv.raise_error()

    def _goto(self, target: Tuple[float, float]) -> None:
        if self.io.plan_path is None:
            steps = [("XY", target)]
        else:
            steps = self.io.plan_path(self._pos(), target)       # raises before anything moves
        for order, point in steps:
            for ax in order:
                t = point[0] if ax == "X" else point[1]
                if abs(t - self.io.axes[ax].position_um()) > 0.01:
                    self.io.axes[ax].move_to_um(t, self.io.abort)
        self.io.push_positions()

    def _offset_for(self, i: int, done: List[Tuple[XY, XY]]) -> Tuple[XY, str]:
        """Chip runs: the correction for sample i = the offset (optimized - predicted) of the nearest device
        already done on the layout, and which one it was."""
        c = self.cfg
        here = c.layout_xy[i] if c.layout_xy is not None else c.targets[i]
        best, src = None, ""
        for k, (pt, off) in enumerate(list(c.seed_offsets) + done):
            d = (pt[0] - here[0]) ** 2 + (pt[1] - here[1]) ** 2
            if best is None or d < best[0]:
                best, src = (d, off), ("calibration" if k < len(c.seed_offsets) else "done")
        return (best[1] if best else (0.0, 0.0)), src

    def _measure(self, n: Optional[int] = None) -> float:
        vals = []
        for _ in range(n or self.cfg.readings):
            self._check()
            vals.append(self.io.read_power())
        return statistics.median(vals)

    def _emit(self, r: SampleResult) -> None:
        self.io.on_result(r)

    def _unbias(self) -> None:
        c = self.cfg
        self.io.supply.apply(c.bias_channel, 0.0, c.bias_limit_a, self._quiet)
        self.io.log(f"Row: bias {c.bias_channel} at 0 V")

    def _measure_target(self) -> float:
        """Median of cfg.readings readings of what the bias aims for: power (W) or the target detector (V)."""
        c = self.cfg
        if not c.by_voltage:
            return self._measure()
        vals = []
        for k in range(c.readings):
            self._check()
            if k:
                self._wait(c.detector_gap_s)
            vals.append(self.io.read_detector(c.target_detector))
        return statistics.median(vals)

    def _in_band(self, p: float) -> bool:
        lo, hi = self.cfg.band()
        return lo <= p <= hi

    def _distance(self, p: float) -> float:
        lo, hi = self.cfg.band()
        return 0.0 if self._in_band(p) else (lo - p if p < lo else p - hi)

    # ---------------------------------------------------------- optimize --
    def _optimize(self, r: SampleResult) -> bool:
        c, io = self.cfg, self.io
        ocfg = io.make_opt_config()
        ocfg.min_start_power_w = 0.5 * c.damaged_below_w     # the damaged / not-damaged call is made here
        if self._lash_um is not None:
            ocfg.lash_um = max(ocfg.lash_um, self._lash_um)

        def report(d: dict) -> None:
            io.opt_report(d)
            io.status(r.index, 0.1, f"{r.name}: optimizing ({d['note']}, {opt.fmt_w(d['power_w'])})")

        # a fresh memory per sample (spots of the previous sample are a whole sample pitch away)
        o = opt.ScanFitOptimizer(ocfg, optimizer_io(io.axes, io.read_power, io.log, report, io.abort,
                                                    after_move=io.push_positions))
        io.pause_monitor()
        try:
            p0 = o.measure_start()
            r.start_w = p0
            if p0 < c.damaged_below_w:
                io.log(f"Row: {r.name}: only {opt.fmt_w(p0)} here; looking +/-{c.look_around_um:g} µm around "
                       "before calling it damaged")
                best = o.look_around(c.look_around_um, c.damaged_below_w)
                if best < c.damaged_below_w:
                    r.status = "damaged"
                    r.note = f"power never above {opt.fmt_w(c.damaged_below_w)} (best {opt.fmt_w(best)})"
                    return False
            try:
                res = o.run()
            except opt.OptimizerError as e:
                r.status, r.note = "not optimized", str(e)
                return False
            r.opt_w = res.final_w
            r.opt_note = getattr(res, "note", "")
            lash = getattr(res, "lash_um", None)
            if lash is not None and lash > ocfg.lash_um + 1e-9:
                self._lash_um = lash
                io.log(f"Row: the stage needed a {lash:g} µm backlash allowance on {r.name}; "
                       "using it for the rest of the row")
            if r.opt_note.startswith("WARNING"):
                r.note = "optimizer " + r.opt_note
            io.on_optimized(r, res)
            if max(res.best_w, res.final_w) < c.damaged_below_w:
                r.status = "damaged"
                r.note = f"power never above {opt.fmt_w(c.damaged_below_w)} after optimizing"
                return False
            return True
        finally:
            io.resume_monitor()
            io.push_positions()

    # -------------------------------------------------------------- bias --
    def _bias(self, r: SampleResult) -> Tuple[float, float, bool]:
        """Find a voltage in [from, to] that puts the target (power or detector voltage) in its band.
        Returns (bias V, target reading, in_band)."""
        c, io, sup = self.cfg, self.io, self.io.supply
        tried: Dict[float, float] = {}
        now = {"v": None}                                        # the voltage the supply is set to

        def at(v: float, first: bool = False) -> float:
            v = round(v, 2)
            now["v"] = v
            if first:
                sup.output_on(c.bias_channel, v, c.bias_limit_a, self._quiet)
            else:
                sup.apply(c.bias_channel, v, c.bias_limit_a, self._quiet)
            self._wait(c.bias_settle_s)
            p = self._measure_target()
            tried[v] = p
            what = f"detector {c.target_detector} " if c.by_voltage else ""
            io.log(f"Row: {r.name}: bias {v:.2f} V -> {what}{c.fmt(p)}")
            io.status(r.index, 0.45, f"{r.name}: biasing, {v:.2f} V -> {what}{c.fmt(p)}")
            return p

        steps = max(0, round((c.bias_to_v - c.bias_from_v) / c.bias_step_v))
        volts = [round(min(c.bias_from_v + k * c.bias_step_v, c.bias_to_v), 2) for k in range(steps + 1)]
        if volts[-1] < round(c.bias_to_v, 2):
            volts.append(round(c.bias_to_v, 2))
        io.pause_monitor()
        try:
            prev_v, prev_p = volts[0], at(volts[0], first=True)
            found = prev_v if self._in_band(prev_p) else None
            for v in volts[1:]:
                if found is not None:
                    break
                p = at(v)
                if self._in_band(p):
                    found = v
                    break
                lo_side = lambda q: q < c.band()[0]
                if lo_side(p) != lo_side(prev_p):                # the band lies between the two steps: refine
                    a, pa, b = prev_v, prev_p, v
                    while round(b - a, 2) > 0.01:
                        m = round((a + b) / 2, 2)
                        if m in (a, b):
                            break
                        pm = at(m)
                        if self._in_band(pm):
                            found = m
                            break
                        if lo_side(pm) == lo_side(pa):
                            a, pa = m, pm
                        else:
                            b = m
                    if found is None:                            # band narrower than 10 mV: take the closer one
                        break
                prev_v, prev_p = v, p
            if found is None:                                    # nothing in the band: the closest voltage
                found = min(tried, key=lambda v: (self._distance(tried[v]), v))
            p_final = tried[found] if now["v"] == found else at(found)
            st = sup.read()[c.bias_channel]
            if st.get("cc"):
                raise hw.HardwareError(f"bias channel {c.bias_channel} is current limiting (CC) at "
                                       f"{st['a']:.3f} A: check the wiring for a short")
            return found, p_final, self._in_band(p_final)
        finally:
            io.resume_monitor()

    # --------------------------------------------------------------- run --
    def run(self) -> List[SampleResult]:
        c, io = self.cfg, self.io
        for r in self.results:
            self._emit(r)
        where = ("at their positions predicted from the chip layout" if c.by_targets else
                 f"{c.step_um:g} µm apart along {'+' if c.sign > 0 else '-'}{c.axis}")
        io.log(f"Row: {len(c.names)} samples {c.names[0]} -> {c.names[-1]}, {where}; "
               f"bias {c.bias_channel} {c.bias_from_v:.2f}-{c.bias_to_v:.2f} V "
               f"for {c.band_text()}; scans {c.scan_begin_nm:g}-"
               f"{c.scan_end_nm:g} nm at {c.scan_speed_nm_s:g} nm/s; damaged below {opt.fmt_w(c.damaged_below_w)}")
        unit = (c.sign * c.step_um, 0.0) if c.axis == "X" else (0.0, c.sign * c.step_um)
        ref, i_ref = self._pos(), 0
        done_offsets: List[Tuple[XY, XY]] = []                  # chip runs: (layout point, optimized - predicted)
        current: Optional[SampleResult] = None
        t_start = time.monotonic()
        self._saver = _Saver(self)
        try:
            self._unbias()
            for i, r in enumerate(self.results):
                current = r
                self._check()
                self._saver.raise_error()
                if io.before_sample is not None:
                    io.before_sample(i, r)
                    self._check()
                r.status = "running"
                self._emit(r)
                if c.by_targets:
                    off, src = self._offset_for(i, done_offsets)
                    target = (c.targets[i][0] + off[0], c.targets[i][1] + off[1])
                    r.target = target
                    here = self._pos()
                    dist = ((target[0] - here[0]) ** 2 + (target[1] - here[1]) ** 2) ** 0.5
                    io.status(i, 0.0, f"{r.name}: moving {dist:,.0f} µm to it")
                    io.log(f"Row: {r.name}: moving {dist:,.0f} µm to its predicted position "
                           f"({target[0]:.1f}, {target[1]:.1f}) µm" +
                           (f", corrected by ({off[0]:+.1f}, {off[1]:+.1f}) µm from the nearest "
                            f"{'calibration device' if src == 'calibration' else 'device done'}" if src else ""))
                    self._goto(target)
                elif i > 0:
                    k = i - i_ref
                    target = (ref[0] + k * unit[0], ref[1] + k * unit[1])
                    io.status(i, 0.0, f"{r.name}: moving {c.step_um * k:g} µm to the next sample")
                    self._goto(target)
                arrival = self._pos()
                io.status(i, 0.05, f"{r.name}: optimizing")
                if not self._optimize(r):
                    io.log(f"Row: {r.name}: {r.status.upper()} ({r.note}); not scanned, moving on")
                    self._goto(arrival)                          # back where the row says it should be
                    self._emit(r)
                    continue
                ref, i_ref = self._pos(), i
                r.x_um, r.y_um = ref
                if c.by_targets:
                    lay = c.layout_xy[i] if c.layout_xy is not None else c.targets[i]
                    done_offsets.append((lay, (ref[0] - c.targets[i][0], ref[1] - c.targets[i][1])))
                if c.by_voltage:                                 # the detector readings need the laser
                    self._wait_laser(i, r.name, "biasing (detector readings use the laser)")
                v, p, in_band = self._bias(r)
                r.bias_v = v
                if c.by_voltage:
                    r.biased_det_v = p
                else:
                    r.biased_w = p
                if not in_band:
                    msg = (f"no voltage in {c.bias_from_v:.2f}-{c.bias_to_v:.2f} V gave "
                           f"{c.band_text()}; closest {v:.2f} V -> {c.fmt(p)}")
                    if c.skip_if_out_of_range:
                        r.status, r.note = f"not scanned ({c.bias_target} out of range)", msg
                        io.log(f"Row: {r.name}: WARNING {msg}; not scanned (as set)")
                        self._unbias()
                        self._emit(r)
                        continue
                    r.note = msg
                    io.log(f"Row: {r.name}: WARNING {msg}; scanning anyway (flagged)")
                path = Path(c.save_dir) / f"{r.name}.csv"
                self._wait_laser(i, r.name, "its scan")
                io.status(i, 0.55, f"{r.name}: laser scan")
                io.scanner.sweep(c.scan_begin_nm, c.scan_end_nm, c.scan_speed_nm_s,
                                 lambda f, t: io.status(i, 0.55 + 0.4 * min(f / 0.8, 1.0), f"{r.name}: {t}"),
                                 io.log, io.abort)
                after = self._measure_target()
                if c.by_voltage:
                    r.after_det_v = after
                else:
                    r.after_w = after
                what = f"detector {c.target_detector}" if c.by_voltage else "power"
                if not self._in_band(after):
                    r.note = (r.note + "; " if r.note else "") + f"{what} after the scan {c.fmt(after)} (out of range)"
                io.log(f"Row: {r.name}: scanned; bias {v:.2f} V, {what} {c.fmt(p)} before / {c.fmt(after)} after "
                       f"the scan")
                self._unbias()
                r.status = "saving..."
                self._emit(r)
                job = self._saver.submit(r, path, "scanned" if in_band else f"scanned ({c.bias_target} out of range)")
                current = None
                if not c.overlap_save:
                    io.status(i, 0.97, f"{r.name}: downloading and saving")
                    while not job.done.wait(0.1):
                        pass
                    self._saver.raise_error()
        except hw.Aborted:
            if current is not None and not current.scanned:
                current.status, current.note = "stopped", "row stopped by user"
                self._emit(current)
            raise
        except Exception as e:
            if current is not None and not current.scanned and current.status not in ("damaged", "not optimized"):
                if self._saver is not None and e is self._saver._error:   # an earlier sample's save failed
                    bad = next((j.r.name for j in self._saver.jobs if j.error is not None), "an earlier sample")
                    current.status, current.note = "stopped", f"row stopped: {bad}'s scan could not be saved"
                else:
                    current.status, current.note = "error", str(e)
                self._emit(current)
            raise
        finally:
            try:
                self._unbias()
            except Exception as e:                           # noqa: BLE001
                io.log(f"Row: ERROR could not put the bias back to 0 V ({e}): check the supply!")
            self._saver.finish(len(self.results) - 1)       # the scans already recorded are always saved
            self._write_summary(time.monotonic() - t_start)
        self._saver.raise_error()
        return self.results

    # ----------------------------------------------------------- summary --
    def counts(self) -> Dict[str, int]:
        out: Dict[str, int] = {}
        for r in self.results:
            key = "scanned" if r.scanned else r.status
            out[key] = out.get(key, 0) + 1
        return out

    def _write_summary(self, seconds: float) -> None:
        c = self.cfg
        path = Path(c.save_dir) / f"{c.summary_prefix}_{c.names[0]}-{c.names[-1]}_{datetime.now():%Y%m%d_%H%M%S}.csv"
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            with open(path, "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["sample", "result", "power_after_move_W", "power_optimized_W", "bias_V",
                            "power_biased_W", "power_after_scan_W", "x_um", "y_um", "file", "note", "optimizer",
                            "bias_target", "detector", "detector_biased_V", "detector_after_scan_V",
                            "predicted_x_um", "predicted_y_um", "moved_to_x_um", "moved_to_y_um"]
                           + (list(c.sample_info[0]) if c.sample_info else []))
                for r in self.results:
                    w.writerow([r.name, r.status, r.start_w, r.opt_w, r.bias_v, r.biased_w, r.after_w,
                                None if r.x_um is None else round(r.x_um, 2),
                                None if r.y_um is None else round(r.y_um, 2), r.file, r.note, r.opt_note,
                                c.bias_target, c.target_detector if c.by_voltage else None,
                                r.biased_det_v, r.after_det_v,
                                *((round(c.targets[r.index][0], 2), round(c.targets[r.index][1], 2))
                                  if c.by_targets else (None, None)),
                                *((round(r.target[0], 2), round(r.target[1], 2)) if r.target else (None, None)),
                                *(c.sample_info[r.index].values() if c.sample_info else ())])
            self.summary_path = path
            n = self.counts()
            ov = (f" (downloads + saving ran during the next sample's move / optimize; the row waited "
                  f"{self.waited_s:.0f} s for them)" if self.cfg.overlap_save else "")
            self.io.log(f"Row: finished in {seconds / 60:.1f} min: " + ", ".join(f"{v} {k}" for k, v in n.items())
                        + f"{ov}. Summary: {path}")
        except OSError as e:
            self.io.log(f"Row: could not write the summary file ({e})")


class _SaveJob:
    def __init__(self, r: SampleResult, path: Path, final_status: str):
        self.r, self.path, self.final_status = r, path, final_status
        self.downloaded = threading.Event()      # the laser's recorder is free again (next sweep may start)
        self.done = threading.Event()            # file written (or failed)
        self.error: Optional[BaseException] = None


class _Saver:
    """Downloads each swept sample from the laser and writes its file, one job at a time and in order, in
    a background thread, so the row can move to the next sample and optimize it meanwhile."""

    def __init__(self, runner: RowRunner):
        import queue
        self.runner, self.io, self.cfg = runner, runner.io, runner.cfg
        self.q: "queue.Queue" = queue.Queue()
        self.last: Optional[_SaveJob] = None
        self.jobs: List[_SaveJob] = []
        self._error: Optional[BaseException] = None
        self._reported = False
        self._abort = threading.Event()          # NOT the row's Stop: recorded scans are still saved
        self._thread = threading.Thread(target=self._loop, name="row-saver", daemon=True)
        self._thread.start()

    def submit(self, r: SampleResult, path: Path, final_status: str) -> _SaveJob:
        job = _SaveJob(r, path, final_status)
        self.last = job
        self.jobs.append(job)
        self.q.put(job)
        return job

    def raise_error(self) -> None:
        """Stop the row if a background download / save failed (reported once)."""
        if self._error is not None and not self._reported:
            self._reported = True
            raise self._error

    def finish(self, i_status: int) -> None:
        """Wait for every submitted job (the row is over: done, stopped or failed), then end the thread."""
        pending = [j for j in self.jobs if not j.done.is_set()]
        if pending:
            names = ", ".join(j.r.name for j in pending)
            self.io.log(f"Row: finishing the download / save of {names}")
            self.io.status(i_status, 0.98, f"saving {names}...")
        for j in pending:
            while not j.done.wait(0.2):
                pass
        self.q.put(None)
        self._thread.join(timeout=5)

    def _loop(self) -> None:
        io, c = self.io, self.cfg
        while True:
            job = self.q.get()
            if job is None:
                return
            r = job.r
            t0 = time.monotonic()
            try:
                if self._error is not None:
                    raise hw.HardwareError("not downloaded: an earlier download failed")
                r.status = "saving (downloading)"
                self.runner._emit(r)
                res = io.scanner.fetch(lambda f, t: None, io.log, self._abort)
                job.downloaded.set()
                t1 = time.monotonic()
                r.status = "saving (writing the file)"
                self.runner._emit(r)
                hw.write_scan_csv(job.path, res, None, c.save_detectors)
                kept = res.keeping(c.save_detectors)
                r.file = job.path.name
                r.status = job.final_status
                cols = " + ".join(["wavelength"] + [f"Fine In {k}" for k, v in ((1, kept.ch1_v), (2, kept.ch2_v))
                                                    if v is not None])
                io.log(f"Row: {r.name}: saved {job.path} ({res.n:,} rows, {cols}; download {t1 - t0:.1f} s, "
                       f"writing {time.monotonic() - t1:.1f} s)")
                self.runner._emit(r)
                try:
                    io.on_scan_saved(r, job.path, kept)
                except Exception as e:                       # noqa: BLE001 - the file is saved; a tab failing is not fatal
                    io.log(f"Row: {r.name}: could not hand the scan to the analysis tabs ({e})")
            except BaseException as e:                       # noqa: BLE001
                job.error = e
                if self._error is None:
                    self._error = e if isinstance(e, Exception) else hw.HardwareError(str(e))
                r.status = "error"
                r.note = (r.note + "; " if r.note else "") + f"scanned but NOT saved: {e}"
                io.log(f"Row: {r.name}: ERROR the scan was recorded but could not be downloaded / saved ({e})")
                self.runner._emit(r)
            finally:
                job.downloaded.set()
                job.done.set()
