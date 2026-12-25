"""
Step 1c: connect to the PM100D, set 1550 nm, and measure noise and read speed.
Close Optical Power Monitor first.

    python 02_test_power_meter.py
    python 02_test_power_meter.py --n 100
"""
import argparse
import time

import numpy as np

import hardware
from align import fmt_w

ap = argparse.ArgumentParser()
ap.add_argument("--n", type=int, default=50, help="number of readings")
ap.add_argument("--sim", action="store_true")
args = ap.parse_args()

_, pm = hardware.connect(sim=args.sim, need_stage=False)
try:
    print(pm.describe())
    vals, t0 = [], time.time()
    for k in range(args.n):
        vals.append(pm.read())
        if k < 5:
            print(f"  reading {k + 1}: {fmt_w(vals[-1])}")
    dt = (time.time() - t0) / args.n
    v = np.array(vals)
    mean = np.nanmean(v)
    print(f"\n{args.n} readings: mean {fmt_w(mean)}, std {fmt_w(np.nanstd(v))} "
          f"({100 * np.nanstd(v) / abs(mean) if mean else float('nan'):.2f} %), "
          f"min {fmt_w(np.nanmin(v))}, max {fmt_w(np.nanmax(v))}")
    print(f"time per reading: {dt * 1000:.1f} ms")
finally:
    pm.close()
