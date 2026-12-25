"""
Peak-finding routines (hardware-agnostic: works with real or simulated Stage/PowerMeter).

    spiral_search  coarse: walk outwards in a square spiral until power > threshold
    line_scan      measure power along one axis
    fit_peak       sub-step peak estimate (Gaussian = parabola in log(power))
    fine_align     alternating X/Y line scans with shrinking range and step
"""
import csv
import math
import os
import time

import numpy as np

import config


class RunLog:
    """Keeps every (x, y, power) measurement so runs can be inspected later."""

    def __init__(self):
        self.rows = []
        self.t0 = time.time()
        self.stamp = time.strftime("%Y%m%d_%H%M%S")

    def add(self, phase, x, y, p):
        self.rows.append((round(time.time() - self.t0, 3), phase, x, y, p))

    def save(self, folder="logs", prefix="peak"):
        os.makedirs(folder, exist_ok=True)
        path = os.path.join(folder, f"{prefix}_{self.stamp}.csv")
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "phase", "x_um", "y_um", "power_W"])
            w.writerows(self.rows)
        return path


def measure(pm, n=1):
    vals = [pm.read() for _ in range(n)]
    vals = [v for v in vals if not math.isnan(v)]
    return float(np.mean(vals)) if vals else float("nan")


def fmt_w(p):
    if p is None or math.isnan(p):
        return "  n/a  "
    for unit, k in (("mW", 1e-3), ("uW", 1e-6), ("nW", 1e-9)):
        if abs(p) >= k:
            return f"{p / k:7.3f} {unit}"
    return f"{p / 1e-12:7.1f} pW"


# ---------------------------------------------------------------------------
def spiral_offsets(n_rings):
    """(i, j) grid offsets in a square spiral, ring by ring, out to ring n_rings."""
    x = y = 0
    yield 0, 0
    dirs = [(1, 0), (0, 1), (-1, 0), (0, -1)]
    leg, d = 1, 0
    while True:
        for _ in range(2):
            dx, dy = dirs[d % 4]
            for _ in range(leg):
                x, y = x + dx, y + dy
                if max(abs(x), abs(y)) > n_rings:
                    return
                yield x, y
            d += 1
        leg += 1


def spiral_search(stage, pm, x0, y0, log, radius=None, step=None, threshold=None, verbose=True):
    """Return (found, x, y, power). If not found, returns the best point seen."""
    radius = config.COARSE_RADIUS_UM if radius is None else radius
    step = config.COARSE_STEP_UM if step is None else step
    threshold = config.FOUND_THRESHOLD_W if threshold is None else threshold
    n_rings = int(radius // step)
    total = (2 * n_rings + 1) ** 2
    best = (-math.inf, x0, y0)
    for k, (i, j) in enumerate(spiral_offsets(n_rings)):
        x, y = x0 + i * step, y0 + j * step
        if not (stage.x.in_window(x) and stage.y.in_window(y)):
            continue
        stage.goto(x, y)
        p = measure(pm)
        log.add("coarse", x, y, p)
        if p > best[0]:
            best = (p, x, y)
        if verbose and k % 25 == 0:
            print(f"  coarse {k:4d}/{total}  ({x:8.2f}, {y:8.2f}) um  {fmt_w(p)}   best {fmt_w(best[0])}")
        if p >= threshold:
            p2 = measure(pm, 2)                      # confirm it's not a noise spike
            log.add("coarse-confirm", x, y, p2)
            if p2 >= threshold:
                if verbose:
                    print(f"  found {fmt_w(p2)} at ({x:.2f}, {y:.2f}) um after {k + 1} points")
                return True, x, y, p2
    stage.goto(best[1], best[2])
    return False, best[1], best[2], best[0]


def line_scan(stage, pm, axis_name, center, half_width, step, log, phase="fine"):
    """Scan one axis around `center` (other axis fixed). Returns (positions, powers)."""
    axis = stage.axes[axis_name]
    n = max(1, int(round(half_width / step)))
    positions = center + step * np.arange(-n, n + 1)
    positions = np.array([p for p in positions if axis.in_window(p)])
    # Visit points in the controller's forward direction so no step needs a backlash overshoot.
    order = positions if axis.sign > 0 else positions[::-1]
    powers = {}
    for p in order:
        axis.move_to(p)
        time.sleep(config.SETTLE_S)
        pw = measure(pm)
        x, y = stage.position()
        log.add(f"{phase}-{axis_name}", x, y, pw)
        powers[p] = pw
    return positions, np.array([powers[p] for p in positions])


def fit_peak(positions, powers):
    """Sub-step peak position. Returns (position, method)."""
    good = ~np.isnan(powers)
    if good.sum() == 0:
        raise RuntimeError("no valid power readings in scan")
    i = int(np.nanargmax(powers))
    pmax = powers[i]
    lo = hi = i
    while lo - 1 >= 0 and good[lo - 1] and powers[lo - 1] >= 0.5 * pmax:
        lo -= 1
    while hi + 1 < len(powers) and good[hi + 1] and powers[hi + 1] >= 0.5 * pmax:
        hi += 1
    if hi - lo < 2:  # widen to at least 3 points if possible
        lo, hi = max(0, i - 1), min(len(powers) - 1, i + 1)
    xs, ps = positions[lo:hi + 1], powers[lo:hi + 1]
    if len(xs) >= 3 and np.all(ps > 0):
        a, b, _ = np.polyfit(xs, np.log(ps), 2)
        if a < 0:
            c = -b / (2 * a)
            if xs.min() <= c <= xs.max():
                return float(c), "fit"
    return float(positions[i]), "max"


def optimize_axis(stage, pm, axis_name, half_width, step, log, verbose=True):
    axis = stage.axes[axis_name]
    center = axis.position()
    pos, pw = line_scan(stage, pm, axis_name, center, half_width, step, log)
    i = int(np.nanargmax(pw))
    target, method = fit_peak(pos, pw)
    edge = i in (0, len(pos) - 1)
    axis.move_to(target)
    time.sleep(config.SETTLE_S)
    p = measure(pm, 2)
    log.add(f"set-{axis_name}", *stage.position(), p)
    if p < 0.9 * pw[i] and method == "fit":         # fit disagreed with reality -> use raw max
        axis.move_to(pos[i])
        time.sleep(config.SETTLE_S)
        p, target, method = measure(pm, 2), float(pos[i]), "max(fallback)"
        log.add(f"set-{axis_name}", *stage.position(), p)
    if verbose:
        note = "  <- peak at scan edge, will re-centre next pass" if edge else ""
        print(f"    {axis_name}: +/-{half_width:.2f} um, step {step:.2f}  ->  "
              f"{target:9.3f} um ({method})  {fmt_w(p)}   [scan max {fmt_w(pw[i])}]{note}")
    return target, p, (pos, pw)


def fine_align(stage, pm, log, passes=None, verbose=True):
    """Alternating X/Y line scans. Returns (x, y, power, scans)."""
    passes = config.FINE_PASSES if passes is None else passes
    scans = []
    repeated = set()
    k = 0
    while k < len(passes):
        hw, step = passes[k]
        if verbose:
            print(f"  pass {k + 1}/{len(passes)}")
        edge_hit = False
        for name in ("x", "y"):
            before = stage.axes[name].position()
            target, p, scan = optimize_axis(stage, pm, name, hw, step, log, verbose)
            scans.append((f"pass{k + 1}-{name}", scan))
            if abs(target - before) > 0.8 * hw:
                edge_hit = True
        # If the peak was near the edge of a scan, repeat this pass once from the new centre.
        if edge_hit and k not in repeated:
            repeated.add(k)
            if verbose:
                print("    peak moved a lot, repeating this pass")
            continue
        k += 1
    x, y = stage.position()
    p = measure(pm, 5)
    log.add("final", x, y, p)
    return x, y, p, scans
