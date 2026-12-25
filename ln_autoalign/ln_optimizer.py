"""
Power optimizer for fibre-to-grating-coupler alignment: scan-and-fit.

Why not hill-climbing: the laser power wanders by a few hundred nW and now and then a single
reading spikes. A hill-climber that compares one reading with another takes those spikes as
"better spots", then spends a long time trying to find them again. This optimizer never
chases a single reading. It finds the centre of the *average* coupling peak:

  1. Scan a line of points along X (default -5..+5 um around the current centre, 1 um apart).
     Each point is the MEDIAN of several readings, so a spike in one reading is thrown away.
  2. Fit a Gaussian (a parabola in log power) to the top of the scan. The fit uses every point,
     so slow wander and noise average out; its centre is the "average highest point".
  3. Move to the fitted centre, then do the same along Y.
  4. Repeat (smaller +/-3 um scans once close) until a scan moves the centre by less than
     `tol_um` (or `rounds`): when the X scan of a later round no longer moves, the previous Y
     scan was already done at that X, so both axes are centred. If the peak is beyond the end
     of a scan, the scan window walks towards it.

Every individual motor move is at most `max_move_um` (2 um). Every scan point and the final
position are approached moving in the + direction, after first going `lash_um` below them,
so lead-screw backlash shifts all of them equally and does not bias the fit. The run time is
fixed by the scan size (about 20 s for a typical run), not by how noisy the laser is.

The hardware is reached through OptimizerIO, so the same code runs on the real stage or the
simulation.
"""
from __future__ import annotations

import math
import statistics
import threading
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

from ln_hardware import Aborted, HardwareError


class OptimizerError(HardwareError):
    """The optimizer stopped because something is wrong (not because of Stop)."""


@dataclass
class OptimizerConfig:
    half_width_um: float = 5.0       # first round: scan +/- this around the current centre
    refine_half_width_um: float = 3.0  # later rounds (already close to the peak): smaller, faster scans
    spacing_um: float = 1.0          # distance between scan points
    max_move_um: float = 2.0         # no single motor move is larger than this
    readings: int = 5                # median of this many readings per point (spike-proof)
    settle_s: float = 0.15           # wait after arriving at a point before reading
    lash_um: float = 8.0             # backlash allowance: points are approached from this far below
    rounds: int = 3                  # at most this many X+Y rounds
    tol_um: float = 0.25             # stop when a round moves the centre less than this on both axes
    max_walk_um: float = 30.0        # how far a scan window may walk if the peak is outside it
    box_um: float = 100.0            # never leave +/- this from where the run started
    min_start_power_w: float = 100e-9  # "general area" threshold (user, 2026-11-12: > 100 nW; was 1 uW)
    fit_floor: float = 0.3           # fit only the points above this fraction of the scan's maximum

    def check(self) -> None:
        if not 0 < self.spacing_um <= self.max_move_um:
            raise ValueError(f"point spacing must be between 0 and the {self.max_move_um:g} um maximum move")
        if min(self.half_width_um, self.refine_half_width_um) < 2 * self.spacing_um:
            raise ValueError("the scan half-widths must be at least two point spacings")
        if self.readings < 1:
            raise ValueError("readings per point must be at least 1")


@dataclass
class OptimizerIO:
    move_by: Callable[[float, float], None]   # relative move (dx_um, dy_um); blocks; may raise Aborted
    read_power: Callable[[], float]            # fresh reading in watts
    log: Callable[[str], None]
    report: Callable[[dict], None]
    abort: threading.Event


@dataclass
class OptimizerResult:
    converged: bool
    reason: str
    iterations: int                   # X+Y rounds done
    start_w: float
    final_w: float
    best_w: float                     # highest point median seen (never a single reading)
    dx_um: float                      # net movement from the start position
    dy_um: float
    scans: list = field(default_factory=list)


def fmt_w(w: float) -> str:
    a = abs(w)
    if a >= 1e-3:
        return f"{w * 1e3:.3f} mW"
    if a >= 1e-6:
        return f"{w * 1e6:.3f} uW"
    return f"{w * 1e9:.1f} nW"


def fit_peak(xs: List[float], ps: List[float], floor: float = 0.3) -> Tuple[str, float, float]:
    """Centre of a coupling peak from a line scan.

    Returns (kind, position, peak_power):
      "fit"  - Gaussian fit to the top of the scan (log-parabola, weighted for constant noise)
      "edge" - the scan rises towards one end: the peak is beyond the scan (position = that end)
      "max"  - no good fit; position of the highest point
    """
    import numpy as np
    x, p = np.asarray(xs, dtype=float), np.asarray(ps, dtype=float)
    i = int(np.argmax(p))
    pmax = float(p[i])
    if pmax <= 0:
        return "max", float(x[i]), pmax
    keep = p >= floor * pmax
    lo, hi = i, i
    while lo > 0 and keep[lo - 1]:
        lo -= 1
    while hi < len(p) - 1 and keep[hi + 1]:
        hi += 1
    xf, pf = x[lo:hi + 1], np.clip(p[lo:hi + 1], pmax * 1e-3, None)
    at_edge = i in (0, len(p) - 1)
    if len(xf) >= 3:
        # ln P = c0 + c1 x + c2 x^2 ; weights ~P make the residuals ~ constant absolute noise
        c2, c1, c0 = np.polyfit(xf - x[i], np.log(pf), 2, w=pf / pmax)
        if c2 < 0:
            x0 = -c1 / (2 * c2) + x[i]
            step = float(np.median(np.diff(x))) if len(x) > 1 else 1.0
            inside = x[0] - 0.5 * step <= x0 <= x[-1] + 0.5 * step
            if inside and not (at_edge and abs(x0 - x[i]) > step):
                x0 = float(min(max(x0, x[0]), x[-1]))
                return "fit", x0, float(math.exp(c0 + c1 * (x0 - x[i]) + c2 * (x0 - x[i]) ** 2))
    if at_edge:
        return "edge", float(x[i]), pmax
    return "max", float(x[i]), pmax


class ScanFitOptimizer:
    def __init__(self, cfg: OptimizerConfig, io: OptimizerIO):
        cfg.check()
        self.cfg, self.io = cfg, io
        self.pos: Dict[str, float] = {"x": 0.0, "y": 0.0}      # commanded offset from the start (um)
        self.last_dir: Dict[str, int] = {"x": 0, "y": 0}       # sign of the last move per axis
        self.best = 0.0
        self.point_noise: List[float] = []                      # spread of readings within points
        self.round = 0

    # ------------------------------------------------------------ motion --
    def _check(self) -> None:
        if self.io.abort.is_set():
            raise Aborted("optimizer stopped")

    def _move_axis(self, axis: str, delta: float) -> None:
        """Relative move along one axis, split into pieces of at most max_move_um."""
        if abs(delta) < 1e-9:
            return
        n = max(1, math.ceil(abs(delta) / self.cfg.max_move_um - 1e-9))
        piece = delta / n
        for _ in range(n):
            self._check()
            new = self.pos[axis] + piece
            other = self.pos["y" if axis == "x" else "x"]
            if max(abs(new), abs(other)) > self.cfg.box_um + 1e-9:
                raise OptimizerError(f"stopped: the next move would leave the +/-{self.cfg.box_um:g} um search area")
            self.io.move_by(piece, 0.0) if axis == "x" else self.io.move_by(0.0, piece)
            self.pos[axis] = new
        self.last_dir[axis] = 1 if delta > 0 else -1

    def _goto(self, axis: str, target: float) -> None:
        """Arrive at `target` moving +, so backlash is taken up the same way every time."""
        cur = self.pos[axis]
        if self.cfg.lash_um <= 0:
            self._move_axis(axis, target - cur)
            return
        if target >= cur - 1e-9 and self.last_dir[axis] > 0:
            self._move_axis(axis, target - cur)                  # already moving +: just continue
            return
        below = min(cur, target) - self.cfg.lash_um
        self._move_axis(axis, below - cur)
        self._move_axis(axis, target - below)

    # -------------------------------------------------------- measuring --
    def _read(self) -> float:
        for attempt in range(3):
            self._check()
            try:
                return self.io.read_power()
            except Aborted:
                raise
            except HardwareError:
                if attempt == 2:
                    raise
        raise HardwareError("power meter read failed")

    def _measure(self, n: Optional[int] = None) -> float:
        """Median of n readings after settling: one spiking reading cannot move the result."""
        self._check()
        if self.cfg.settle_s > 0 and self.io.abort.wait(self.cfg.settle_s):
            raise Aborted("optimizer stopped")
        vals = [self._read() for _ in range(n or self.cfg.readings)]
        med = statistics.median(vals)
        if len(vals) >= 3:
            mad = statistics.median(abs(v - med) for v in vals) * 1.4826
            self.point_noise.append(mad / math.sqrt(len(vals)))
        self.best = max(self.best, med)
        return med

    def _report(self, note: str, power: float) -> None:
        self.io.report(dict(iteration=self.round, step_um=self.cfg.spacing_um, power_w=power, best_w=self.best,
                            dx_um=self.pos["x"], dy_um=self.pos["y"], note=note))

    # ------------------------------------------------------------- scans --
    def _half_width(self) -> float:
        return self.cfg.half_width_um if self.round <= 1 else self.cfg.refine_half_width_um

    def _scan(self, axis: str, centre: float) -> Tuple[List[float], List[float]]:
        n = max(2, round(self._half_width() / self.cfg.spacing_um))
        xs = [centre + (k - n) * self.cfg.spacing_um for k in range(2 * n + 1)]
        self._goto(axis, xs[0])
        ps = []
        for k, x in enumerate(xs):
            if k:
                self._move_axis(axis, x - self.pos[axis])        # + direction, one spacing
            p = self._measure()
            ps.append(p)
            self._report(f"round {self.round}: {axis.upper()} scan point {k + 1}/{len(xs)}", p)
        return xs, ps

    def _optimize_axis(self, axis: str, centre: float, scans: list) -> Tuple[float, str]:
        walked = 0.0
        while True:
            xs, ps = self._scan(axis, centre)
            kind, x_new, p_peak = fit_peak(xs, ps, self.cfg.fit_floor)
            scans.append(dict(round=self.round, axis=axis, xs=xs, ps=ps, kind=kind, centre=x_new, peak_w=p_peak))
            noise = statistics.median(self.point_noise) if self.point_noise else 0.0
            if max(ps) - min(ps) < 4 * noise:                    # no visible peak at all
                self.io.log(f"Optimizer: {axis.upper()} scan is flat within the noise; keeping {centre:+.2f} um")
                return centre, "flat"
            if kind == "edge" and walked + self._half_width() <= self.cfg.max_walk_um + 1e-9:
                walked += abs(x_new - centre)
                self.io.log(f"Optimizer: power still rising at the {axis.upper()} scan edge; "
                            f"moving the scan window to {x_new:+.1f} um")
                centre = x_new
                continue
            if kind == "edge":
                self.io.log(f"Optimizer: {axis.upper()} peak still beyond the scan after walking "
                            f"{walked:.0f} um; using the edge")
            elif kind == "fit":
                self.io.log(f"Optimizer: {axis.upper()} centre {x_new:+.2f} um (fit peak {fmt_w(p_peak)})")
            else:
                self.io.log(f"Optimizer: {axis.upper()} no clean peak shape; using the highest point {x_new:+.2f} um")
            return x_new, kind

    # ------------------------------------------------------ row helpers --
    def measure_start(self) -> float:
        """Power here as the run would measure it (median of max(9, 2 x readings))."""
        return self._measure(max(9, 2 * self.cfg.readings))

    def look_around(self, half_um: float, threshold_w: float) -> float:
        """For a sample that reads below threshold_w right after a move: probe the 8 points of a
        +/-half_um square around the current position (moves still <= max_move_um, approached from
        below). Stops at the first point reaching threshold_w and stays there; otherwise finishes at the
        best point. Returns that point's median power. run() afterwards starts from there."""
        cx, cy = self.pos["x"], self.pos["y"]
        best = (self._measure(), cx, cy)
        for kx, ky in ((-1, -1), (0, -1), (1, -1), (1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0)):
            tx, ty = cx + kx * half_um, cy + ky * half_um
            self._goto("y", ty)
            self._goto("x", tx)
            p = self._measure()
            self._report(f"looking around: {kx * half_um:+g}, {ky * half_um:+g} um", p)
            if p > best[0]:
                best = (p, tx, ty)
            if p >= threshold_w:
                return p
        self._goto("y", best[2])
        self._goto("x", best[1])
        return best[0]

    # --------------------------------------------------------------- run --
    def run(self) -> OptimizerResult:
        cfg, log = self.cfg, self.io.log
        p0 = self._measure(max(9, 2 * cfg.readings))
        if p0 < cfg.min_start_power_w:
            raise OptimizerError(
                f"power is only {fmt_w(p0)}; the optimizer needs at least {fmt_w(cfg.min_start_power_w)} "
                "(get into the general area of the structure first)")
        n_pts = 2 * max(2, round(cfg.half_width_um / cfg.spacing_um)) + 1
        log(f"Optimizer: start {fmt_w(p0)}. Scanning X and Y over +/-{cfg.half_width_um:g} um "
            f"({n_pts} points, {cfg.spacing_um:g} um apart, median of {cfg.readings} readings each), "
            f"moves <= {cfg.max_move_um:g} um")
        centre = {"x": self.pos["x"], "y": self.pos["y"]}      # (0, 0) unless look_around moved first
        scans: list = []
        converged, reason = False, f"did {cfg.rounds} rounds"
        for self.round in range(1, cfg.rounds + 1):
            shift = {}
            for axis in ("x", "y"):
                new, _ = self._optimize_axis(axis, centre[axis], scans)
                shift[axis] = new - centre[axis]
                centre[axis] = new
                self._goto(axis, new)
                if self.round >= 2 and axis == "x" and abs(shift["x"]) < cfg.tol_um:
                    # the last Y scan was already done at this X, so Y is centred too
                    break
            log(f"Optimizer: round {self.round} moved the centre by {shift['x']:+.2f} um (X)"
                + (f", {shift['y']:+.2f} um (Y)" if "y" in shift else ""))
            if all(abs(v) < cfg.tol_um for v in shift.values()):
                converged, reason = True, f"centred on the peak (the last scan moved it < {cfg.tol_um:g} um)"
                break
        final = self._measure(max(9, 2 * cfg.readings))
        self._report("done", final)
        res = OptimizerResult(converged, reason, self.round, p0, final, self.best,
                              self.pos["x"], self.pos["y"], scans)
        log(f"Optimizer: {reason}. {fmt_w(p0)} -> {fmt_w(final)} after {self.round} round(s) "
            f"(moved {self.pos['x']:+.2f}, {self.pos['y']:+.2f} um from the start)")
        return res