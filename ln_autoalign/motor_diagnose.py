"""
Z825B / KDC101 motion diagnostic: shows why a move jumps or overshoots, with numbers.

Close Kinesis and the GUI first. The fibre should be somewhere safe: each axis moves at most
(largest step + the controller's backlash setting) around where it is now, in the chip plane,
and ends where it started. Height is never touched.

    py -3.12 motor_diagnose.py                 (both axes, test steps 5 and 20 um)
    py -3.12 motor_diagnose.py --axis X --steps 2 5 20

For each axis it
  1. prints the controller settings that shape a move (velocity, acceleration, the K-Cube's own
     backlash correction, jog and limit settings, status);
  2. makes +step / -step test moves with the controller AS FOUND (what Kinesis left in it),
     then with the GUI's settings (slow profile, backlash correction off), using exactly the
     same move code as the GUI, which samples the position every ~10 ms;
  3. reports for every move how far it went past its target, where it ended and how long it took;
  4. puts the original settings back (velocity, backlash correction, position counter).
The report is printed and saved as motor_diagnose_<date>_<time>.txt next to this script.
"""
from __future__ import annotations

import argparse
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import ln_hardware as hw

HERE = Path(__file__).resolve().parent
_lines: list = []


def out(msg: str = "") -> None:
    print(msg, flush=True)
    _lines.append(msg)


def um(counts) -> float:
    return counts / hw.COUNTS_PER_UM


def mm_s(counts_s) -> float:
    return counts_s / hw.COUNTS_PER_UM / 1000.0


def dump_settings(dev) -> dict:
    """Print the controller settings that shape a move; returns the ones we restore."""
    found = {}
    def show(label, fn):
        try:
            v = fn()
            out(f"     {label:<26} {v}")
            return v
        except Exception as e:                                   # noqa: BLE001
            out(f"     {label:<26} (could not read: {e})")
            return None
    show("stage", dev.get_stage)
    vel = show("velocity (raw counts)", dev.get_velocity_parameters)
    if vel is not None:
        found["velocity"] = vel
        out(f"     {'  = max velocity':<26} {mm_s(vel.max_velocity):.3f} mm/s, acceleration "
            f"{mm_s(vel.acceleration):.3f} mm/s^2")
    gm = show("backlash correction (raw)", dev.get_gen_move_parameters)
    if gm is not None:
        found["backlash_counts"] = int(gm.backlash_distance)
        out(f"     {'  = backlash correction':<26} {um(gm.backlash_distance):.2f} um "
            + ("(ON: every negative move overshoots by this, then comes back)" if gm.backlash_distance else "(off)"))
    jog = show("jog (raw)", dev.get_jog_parameters)
    if jog is not None:
        out(f"     {'  = jog step / speed':<26} {um(jog.step_size):.2f} um, {mm_s(jog.max_velocity):.3f} mm/s")
    show("limit switches (raw)", dev.get_limit_switch_parameters)
    show("status", dev.get_status)
    found["counter"] = show("position counter", dev.get_position)
    return found


def test_moves(axis: hw.Axis, steps: list, label: str, abort: threading.Event) -> list:
    """+s then -s for every step size; returns rows of results (ends where it started)."""
    rows = []
    out(f"\n   {label}")
    out(f"     {'move':>10}  {'went past target':>17}  {'ended vs target':>16}  {'time':>7}")
    for s in steps:
        for d in (+s, -s):
            t0 = time.monotonic()
            axis.move_by_um(d, abort)
            dt = time.monotonic() - t0
            rows.append(dict(step=d, over=axis.last_overshoot_um, err=axis.last_error_um, dt=dt))
            flag = "   <-- jump" if axis.last_overshoot_um > hw.OVERSHOOT_WARN_UM else ""
            out(f"     {d:>+8.1f} um  {axis.last_overshoot_um:>14.2f} um  {axis.last_error_um:>+13.2f} um  "
                f"{dt:>5.2f} s{flag}")
            time.sleep(0.2)
    return rows


def verdict(name: str, found_bl_um: float, as_found: list, gui: list) -> None:
    neg_a = max((r["over"] for r in as_found if r["step"] < 0), default=0.0)
    pos_a = max((r["over"] for r in as_found if r["step"] > 0), default=0.0)
    neg_g = max((r["over"] for r in gui if r["step"] < 0), default=0.0)
    pos_g = max((r["over"] for r in gui if r["step"] > 0), default=0.0)
    err_g = max((abs(r["err"]) for r in gui), default=0.0)
    lim = hw.OVERSHOOT_WARN_UM
    out(f"\n   Axis {name}:")
    if neg_a > lim and pos_a <= lim:
        out(f"   - As found, NEGATIVE moves (left/down) went up to {neg_a:.1f} um past the target and came back, "
            f"positive moves did not. That is the K-Cube's backlash correction ({found_bl_um:.1f} um).")
    elif neg_a > lim or pos_a > lim:
        out(f"   - As found, moves overshot in both directions (positive {pos_a:.1f} um, negative {neg_a:.1f} um).")
    else:
        out("   - As found, no move overshot.")
    if neg_g <= lim and pos_g <= lim:
        out(f"   - With the GUI's settings no move overshot (largest {max(neg_g, pos_g):.2f} um): left/down now do "
            "exactly the reverse of right/up.")
    elif neg_g > lim and pos_g <= lim:
        out(f"   - PROBLEM: with the GUI's settings negative moves still overshoot ({neg_g:.1f} um). The backlash "
            "setting did not take effect; send this report.")
    else:
        out(f"   - PROBLEM: with the GUI's settings moves overshoot in both directions (up to {max(neg_g, pos_g):.1f} um): "
            "the servo is overshooting. Lower the acceleration in the GUI (e.g. 0.3 mm/s^2) and run this again "
            "with --accel 0.3.")
    if err_g > hw.ENDPOINT_WARN_UM:
        out(f"   - PROBLEM: moves ended up to {err_g:.1f} um from their target with the GUI's settings.")
    else:
        out(f"   - Moves ended within {err_g:.2f} um of their target.")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--axis", choices=["X", "Y", "both"], default="both")
    ap.add_argument("--steps", type=float, nargs="+", default=[5.0, 20.0], help="test step sizes in um")
    ap.add_argument("--speed", type=float, default=hw.MOTOR_SPEED_MM_S, help="GUI speed to test (mm/s)")
    ap.add_argument("--accel", type=float, default=hw.MOTOR_ACCEL_MM_S2, help="GUI acceleration to test (mm/s^2)")
    a = ap.parse_args()
    if max(abs(s) for s in a.steps) > 100:
        out("Test steps are limited to 100 um.")
        return 2

    out(f"KDC101 / Z825B motion diagnostic  {datetime.now():%Y-%m-%d %H:%M:%S}")
    names = ["X", "Y"] if a.axis == "both" else [a.axis]
    abort = threading.Event()
    results = []
    for name in names:
        out(f"\n=== Axis {name} (S/N {hw.STAGE_SERIALS[name]}) ===")
        axis = hw.Z825BAxis(name, hw.STAGE_SERIALS[name])
        try:
            from pylablib.devices import Thorlabs
            dev = Thorlabs.KinesisMotor(axis.serial, scale="step")
        except Exception as e:                                   # noqa: BLE001
            out(f"   could not open the KDC101 ({e}). Close Kinesis and the GUI, check the USB cable.")
            continue
        found: dict = {}
        try:
            out("   Controller settings as found (left by Kinesis / the stage defaults):")
            found = dump_settings(dev)
            vel = found.get("velocity")
            bl_counts = found.get("backlash_counts", 0)
            # hand the open device to the GUI's axis class, so the GUI's own move code is tested
            axis._dev, axis._timeout_exc, axis._log = dev, Thorlabs.ThorlabsTimeoutError, (lambda m: out("     " + m))
            axis.homed = axis._read_homed()
            if axis.homed:
                out("   The controller is homed: its counter (absolute position) is kept.")
                found.pop("counter", None)                      # nothing to put back
            else:
                dev.set_position_reference(int(round(hw.REFERENCE_UM * hw.COUNTS_PER_UM)))   # room both ways, no motion
            axis.origin_um = axis.position_um()
            axis._motion_sent = True
            if vel is not None:
                axis.speed_mm_s, axis.accel_mm_s2 = mm_s(vel.max_velocity), mm_s(vel.acceleration)
            a_rows = test_moves(axis, a.steps, f"Test 1: as found (backlash correction {um(bl_counts):.2f} um, "
                                               f"{axis.speed_mm_s:.3f} mm/s, {axis.accel_mm_s2:.3f} mm/s^2)", abort)
            dev.setup_gen_move(backlash_distance=int(round(hw.CONTROLLER_BACKLASH_UM * hw.COUNTS_PER_UM)))
            axis._motion_sent = False
            axis.set_motion(a.speed, a.accel)
            bl_now = um(dev.get_gen_move_parameters().backlash_distance)
            g_rows = test_moves(axis, a.steps, f"Test 2: GUI settings (backlash correction {bl_now:.2f} um, "
                                               f"{axis.speed_mm_s:.3f} mm/s, {axis.accel_mm_s2:.3f} mm/s^2)", abort)
            results.append((name, um(bl_counts), a_rows, g_rows))
        except Exception as e:                                   # noqa: BLE001
            out(f"   ERROR during the test: {e}")
        finally:
            try:
                if "backlash_counts" in found:
                    dev.setup_gen_move(backlash_distance=found["backlash_counts"])
                if found.get("velocity") is not None:
                    v = found["velocity"]
                    dev.setup_velocity(acceleration=v.acceleration, max_velocity=v.max_velocity)
                if found.get("counter") is not None:
                    dev.set_position_reference(int(found["counter"]))
                out("   Original controller settings restored.")
            except Exception as e:                               # noqa: BLE001
                out(f"   could not restore every setting ({e}); power-cycling the K-Cube restores them.")
            try:
                dev.close()
            except Exception:
                pass

    out("\n=== What this means ===")
    for name, bl, a_rows, g_rows in results:
        verdict(name, bl, a_rows, g_rows)
    path = HERE / f"motor_diagnose_{datetime.now():%Y%m%d_%H%M%S}.txt"
    try:
        path.write_text("\n".join(_lines) + "\n", encoding="utf-8")
        print(f"\nReport saved to {path}")
    except OSError:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
