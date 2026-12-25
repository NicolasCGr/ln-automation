"""
Step 1b: connect to both KDC101s, print their settings and make small test moves.
Close Kinesis first. Optical Power Monitor can stay open so you can watch the power change.

    python 01_test_motors.py              # default: +/-10 um test moves
    python 01_test_motors.py --dist 5     # smaller moves
    python 01_test_motors.py --sim        # no hardware

The stage is never homed (homing drives to the limit switch, millimetres away).
"""
import argparse
import time

import config
import hardware

ap = argparse.ArgumentParser()
ap.add_argument("--dist", type=float, default=10.0, help="test move distance in um")
ap.add_argument("--sim", action="store_true")
args = ap.parse_args()

stage, _ = hardware.connect(sim=args.sim, need_pm=False)
try:
    print("Connected:")
    for axis in stage.axes.values():
        print("  " + axis.describe())

    d = args.dist
    input(f"\nAbout to move X then Y by +{d} um and back, then 5 x 0.5 um steps.\n"
          f"Check nothing can collide, then press Enter (Ctrl+C to abort)... ")

    for name, axis in stage.axes.items():
        start = axis.position()
        print(f"\n[{name}] start {start:.3f} um")
        for label, target in ((f"+{d}", start + d), ("back", start)):
            t0 = time.time()
            got = axis.move_to(target)
            print(f"  {label:>6}: target {target:9.3f}  actual {got:9.3f}  "
                  f"error {got - target:+.3f} um  ({time.time() - t0:.2f} s)")
        print("  fine steps (forward, 0.5 um):")
        for k in range(1, 6):
            target = start + 0.5 * k
            got = axis.move_to(target)
            print(f"    step {k}: target {target:9.3f}  actual {got:9.3f}  error {got - target:+.3f} um")
        axis.move_to(start)
        print(f"  returned to {axis.position():.3f} um")

    print("\nDirection check: note which way each axis moved physically for '+'.")
    print("If that's the opposite of what you want, set X_SIGN / Y_SIGN = -1 in config.py.")
except KeyboardInterrupt:
    print("\nAborted, stopping motors.")
    stage.stop()
finally:
    stage.close()
