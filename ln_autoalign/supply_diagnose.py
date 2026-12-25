"""
Siglent SPD3303C diagnostic (READ-ONLY: changes no setting and no output).

Close EasyPowerX and the GUI first, then on the lab PC:
    py -3.12 supply_diagnose.py
    py -3.12 supply_diagnose.py --address "USB0::0x0483::0x7540::SPD3EDCD3R1594::INSTR"

What it does:
  1. lists every instrument NI-VISA can see and marks the Siglent supply (USB 0x0483 / 0x7540)
  2. opens it with an exclusive lock (fails clearly if EasyPowerX still has it)
  3. asks *IDN? four ways (immediate query; write, wait 50 / 150 / 400 ms, read) to show which
     timing this unit answers to (the GUI waits SUPPLY_CMD_GAP_S = 0.10 s)
  4. reads both channels' settings and measurements, SYSTem:STATus? (decoded) and SYSTem:ERRor?
  5. saves everything to supply_diagnose_<date>.txt next to this script
"""
from __future__ import annotations

import argparse
import sys
import time
from datetime import datetime
from pathlib import Path

import ln_hardware as hw

HERE = Path(__file__).resolve().parent
lines: list[str] = []


def out(msg: str = "") -> None:
    print(msg)
    lines.append(msg)


def ask(res, cmd: str, wait_s: float) -> str:
    res.write(cmd)
    time.sleep(wait_s)
    return res.read().strip()


def try_ask(res, cmd: str, wait_s: float = hw.SUPPLY_CMD_GAP_S) -> str:
    try:
        ans = ask(res, cmd, wait_s)
        time.sleep(hw.SUPPLY_CMD_GAP_S)
        return ans
    except Exception as e:                               # noqa: BLE001
        drain(res)
        return f"(no answer: {e})"


def drain(res) -> None:
    old = res.timeout
    try:
        res.timeout = 300
        res.read()
    except Exception:
        pass
    finally:
        res.timeout = old
    time.sleep(0.3)


def main() -> int:
    ap = argparse.ArgumentParser(description="Read-only check of the Siglent SPD3303C bias supply")
    ap.add_argument("--address", default=hw.SUPPLY_ADDRESS, help="VISA resource string (default: find it)")
    args = ap.parse_args()
    out(f"supply_diagnose  {datetime.now():%Y-%m-%d %H:%M:%S}   Python {sys.version.split()[0]}")
    try:
        import pyvisa
        from pyvisa import constants, errors
    except ImportError:
        out("pyvisa is not installed:  py -3.12 -m pip install pyvisa")
        return 1
    out(f"pyvisa {pyvisa.__version__}")
    try:
        rm = pyvisa.ResourceManager()
    except Exception as e:                               # noqa: BLE001
        out(f"NI-VISA could not be started ({e}). Is NI-VISA installed?")
        return 1
    out(f"VISA library: {rm.visalib}")

    # 1. what NI-VISA sees
    try:
        names = list(rm.list_resources("?*::INSTR"))
    except Exception as e:                               # noqa: BLE001
        names = []
        out(f"list_resources failed: {e}")
    out(f"\nInstruments NI-VISA sees ({len(names)}):")
    sig = []
    for n in names:
        f = n.split("::")
        try:
            ids = (int(f[1], 0), int(f[2], 0))
        except (IndexError, ValueError):
            ids = None
        mark = "   <-- Siglent SPD3303" if ids in hw.SUPPLY_USB_IDS else ""
        if mark:
            sig.append(n)
        out(f"  {n}{mark}")
    address = args.address or (sig[0] if sig else "")
    if not address:
        out("\nNo Siglent SPD3303 in that list. Check the USB cable (back panel), that the supply is on, and that "
            "NI MAX shows it. If NI MAX lists it under another name, run with --address \"<that name>\".")
        return 1

    # 2. open
    out(f"\nOpening {address} (exclusive lock)...")
    try:
        res = rm.open_resource(address, access_mode=constants.AccessModes.exclusive_lock, open_timeout=1000)
    except errors.VisaIOError as e:
        if e.error_code == constants.StatusCode.error_resource_locked:
            out("LOCKED by another program: close EasyPowerX (and the GUI), then run this again.")
        else:
            out(f"could not open it: {e}")
        return 1
    res.write_termination = "\n"
    res.read_termination = "\n"
    res.timeout = hw.SUPPLY_TIMEOUT_MS
    try:
        # 3. *IDN? timing
        out("\n*IDN? timing test:")
        works = []
        try:
            a = res.query("*IDN?").strip()
            out(f"  immediate query        -> {a!r}")
            works.append("immediate")
        except Exception as e:                           # noqa: BLE001
            out(f"  immediate query        -> no answer ({e})")
            drain(res)
        for w in (0.05, 0.15, 0.40):
            time.sleep(0.2)
            try:
                a = ask(res, "*IDN?", w)
                out(f"  write, wait {w * 1000:3.0f} ms, read -> {a!r}")
                works.append(f"{w * 1000:.0f} ms")
            except Exception as e:                       # noqa: BLE001
                out(f"  write, wait {w * 1000:3.0f} ms, read -> no answer ({e})")
                drain(res)
        if not works:
            out("  NOTHING answered. Unplug / re-plug the USB cable or power-cycle the supply, make sure EasyPowerX is "
                "closed, and run this again.")
            return 1
        out(f"  answered with: {', '.join(works)}")

        # 4. state (read-only)
        time.sleep(0.2)
        out("\nState (nothing is changed):")
        out(f"  SYSTem:VERSion?  {try_ask(res, 'SYSTem:VERSion?')}")
        st_txt = try_ask(res, "SYSTem:STATus?")
        out(f"  SYSTem:STATus?   {st_txt}")
        try:
            st = int(st_txt.strip('"'), 16)
            mode = {1: "independent", 2: "parallel", 3: "series"}.get((st >> 2) & 3, f"? ({(st >> 2) & 3})")
            out(f"    -> CH1 {'ON' if st >> 4 & 1 else 'OFF'} {'CC' if st & 1 else 'CV'},  "
                f"CH2 {'ON' if st >> 5 & 1 else 'OFF'} {'CC' if st >> 1 & 1 else 'CV'},  mode {mode}")
        except ValueError:
            out("    -> not a hex number: the GUI will run without ON/OFF and CV/CC indication")
        for ch in hw.SUPPLY_CHANNELS:
            out(f"  {ch}: set {try_ask(res, f'{ch}:VOLTage?')} V / {try_ask(res, f'{ch}:CURRent?')} A,  "
                f"measured {try_ask(res, f'MEASure:VOLTage? {ch}')} V / {try_ask(res, f'MEASure:CURRent? {ch}')} A")
        out(f"  SYSTem:ERRor?    {try_ask(res, 'SYSTem:ERRor?')}")
    finally:
        res.close()
        rm.close()
    out("\nDone. Nothing was changed on the supply.")
    return 0


if __name__ == "__main__":
    code = main()
    try:
        path = HERE / f"supply_diagnose_{datetime.now():%Y%m%d_%H%M%S}.txt"
        path.write_text("\n".join(lines) + "\n", encoding="utf-8")
        print(f"(saved to {path.name})")
    except OSError:
        pass
    sys.exit(code)
