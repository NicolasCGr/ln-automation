"""
Step 1d: find the exact coupling peak of the nearest device.
Close Kinesis and Optical Power Monitor first.

  1. If power is already above FOUND_THRESHOLD_W (1 uW), skip to step 2. Otherwise
     spiral outwards from the current position until it is (coarse search).
  2. Alternate X and Y line scans with shrinking range/step and fit each one
     to land on the peak (fine search).

    python 03_find_peak.py              # coarse (if needed) + fine
    python 03_find_peak.py --no-coarse  # fine only (you've already got > 1 uW)
    python 03_find_peak.py --plot       # also save a PNG of the scans
    python 03_find_peak.py --sim        # simulated stage + meter, no hardware

Every reading is saved to logs/peak_<date>_<time>.csv. Ctrl+C stops the motors.
"""
import argparse
import time

import align
import config
import hardware
from align import fmt_w

ap = argparse.ArgumentParser()
ap.add_argument("--no-coarse", action="store_true", help="skip the spiral search")
ap.add_argument("--radius", type=float, default=config.COARSE_RADIUS_UM, help="spiral radius, um")
ap.add_argument("--step", type=float, default=config.COARSE_STEP_UM, help="spiral step, um")
ap.add_argument("--plot", action="store_true", help="save a PNG of the scans (needs matplotlib)")
ap.add_argument("--sim", action="store_true", help="use simulated hardware")
ap.add_argument("--seed", type=int, default=None, help="random seed for --sim")
ap.add_argument("--yes", action="store_true", help="don't ask for confirmation before moving")
args = ap.parse_args()

stage, pm = hardware.connect(sim=args.sim, seed=args.seed)
log = align.RunLog()
t_start = time.time()
try:
    for axis in stage.axes.values():
        print(axis.describe())
    x0, y0 = stage.set_safety_box()
    p0 = align.measure(pm, 3)
    print(f"\nStart: ({x0:.2f}, {y0:.2f}) um, {fmt_w(p0)}. "
          f"Safety box +/-{config.MAX_TRAVEL_UM:.0f} um around here.")
    if not (args.yes or args.sim):
        input("Press Enter to start (Ctrl+C to abort)... ")
    log.add("start", x0, y0, p0)

    if p0 < config.FOUND_THRESHOLD_W:
        if args.no_coarse:
            print(f"Power is below {fmt_w(config.FOUND_THRESHOLD_W)} and --no-coarse was given; "
                  "fine search may not converge.")
        else:
            print(f"\nCoarse spiral search: radius {args.radius} um, step {args.step} um")
            found, x, y, p = align.spiral_search(stage, pm, x0, y0, log,
                                                 radius=args.radius, step=args.step)
            if not found:
                print(f"No device above {fmt_w(config.FOUND_THRESHOLD_W)} within {args.radius} um. "
                      f"Best was {fmt_w(p)} at ({x:.2f}, {y:.2f}) um; stage left there.")
                raise SystemExit
    else:
        print("Already above threshold, skipping coarse search.")

    print("\nFine search")
    x, y, p, scans = align.fine_align(stage, pm, log)
    print(f"\nPEAK: x = {x:.3f} um, y = {y:.3f} um, power = {fmt_w(p)}  "
          f"(moved {x - x0:+.2f}, {y - y0:+.2f} um from start, {time.time() - t_start:.0f} s)")

    if args.sim:
        world = stage.world
        lx, ly = world.load["x"], world.load["y"]
        dx, dy, pk = world.nearest_device(lx, ly)
        print(f"[sim] true peak of nearest device: {fmt_w(world.true_power(dx, dy))}; "
              f"stage is {lx - dx:+.3f}, {ly - dy:+.3f} um from it -> "
              f"{100 * world.true_power(lx, ly) / world.true_power(dx, dy):.1f} % of max")

    if args.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axs = plt.subplots(1, 2, figsize=(11, 4))
        pts = [r for r in log.rows if r[4] == r[4]]          # drop NaN readings
        sc = axs[0].scatter([r[2] for r in pts], [r[3] for r in pts],
                            c=[r[4] * 1e6 for r in pts], s=18, cmap="viridis")
        fig.colorbar(sc, ax=axs[0], label="power (uW)")
        axs[0].plot(x, y, "r+", ms=14, mew=2)
        axs[0].set(xlabel="x (um)", ylabel="y (um)", title="every measurement (+ = final peak)")
        for name, (pos, pw) in scans:
            axs[1].plot(pos - (x if name.endswith("x") else y), pw * 1e6, ".-", label=name)
        axs[1].set(xlabel="offset from final peak (um)", ylabel="power (uW)", title="fine line scans")
        axs[1].legend(fontsize=7)
        fig.tight_layout()
        path = log.save().replace(".csv", ".png")
        fig.savefig(path, dpi=120)
        print(f"plot saved: {path}")

except KeyboardInterrupt:
    print("\nAborted, stopping motors.")
    stage.stop()
except hardware.SafetyError as e:
    print(f"\nStopped by safety box: {e}")
finally:
    if log.rows:
        print(f"log saved: {log.save()}")
    stage.close()
    pm.close()
