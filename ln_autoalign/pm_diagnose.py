"""
Power meter (PM100D2 / PM100D) diagnostic: find out why the GUI's power reading differs from the Thorlabs OPM.
 
    1. Note the power the OPM shows, then CLOSE the OPM (and the GUI).
    2. Leave the fibre and the laser exactly as they are.
    3. py -3.12 pm_diagnose.py --opm 2.55uW        (use the number the OPM showed;
                                                     for dBm write it as --opm=-25.9dBm)
 
Works with the PM100D2 (Thorlabs TLPMX driver, the OPM's default) and the older PM100D
(NI-VISA), using the same connection code as the GUI (ln_hardware.py must be in this folder).
Options: --wavelength 1550  --averaging 10  (what the GUI uses)  --address USB0::...
 
What it does (about 20 s, nothing moves):
  1. reads every meter setting that changes the reading, exactly as the OPM left them,
     and takes readings with those settings (these should match the OPM's number);
  2. applies the GUI's settings ONE AT A TIME (power mode + unit W, wavelength,
     auto-range, averaging) and reads after each, so the setting that changes the
     number is named;
  3. cross-checks the power against the raw photocurrent and the responsivity;
  4. puts the OPM's settings back.
The report is printed and saved as pm_diagnose_<date>_<time>.txt next to this script.
"""
from __future__ import annotations
 
import argparse
import math
import re
import statistics
import sys
import time
from datetime import datetime
from pathlib import Path
 
DEFAULT_ADDRESS = ""          # "" = find the meter automatically (PM100D2 / PM100D, TLPMX or NI-VISA)
HERE = Path(__file__).resolve().parent
_lines: list = []
 
 
def out(msg: str = "") -> None:
    print(msg, flush=True)
    _lines.append(msg)
 
 
def fmt_w(w) -> str:
    if w is None or not isinstance(w, (int, float)) or not math.isfinite(w):
        return "n/a"
    a = abs(w)
    if a >= 1e-3:
        return f"{w * 1e3:.4g} mW"
    if a >= 1e-6:
        return f"{w * 1e6:.4g} uW"
    return f"{w * 1e9:.4g} nW"
 
 
def parse_power(text: str) -> float:
    """'2.55uW', '2.55 µW', '350nW', '-25.9 dBm', '2.5e-6' -> watts."""
    t = text.strip().replace("µ", "u").replace("μ", "u").replace(" ", "")
    m = re.fullmatch(r"([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)(nW|uW|mW|W|dBm)?", t, re.IGNORECASE)
    if not m:
        raise ValueError(f"can't read the power '{text}' (examples: 2.55uW, 350nW, -25.9dBm)")
    v, unit = float(m.group(1)), (m.group(2) or "W").lower()
    if unit == "dbm":
        return 1e-3 * 10 ** (v / 10)
    return v * {"nw": 1e-9, "uw": 1e-6, "mw": 1e-3, "w": 1.0}[unit]
 
 
class Meter:
    def __init__(self, inst):
        self.inst = inst
 
    def q(self, cmd: str) -> str:
        return self.inst.query(cmd).strip()
 
    def qf(self, cmd: str):
        try:
            return float(self.q(cmd))
        except Exception:
            return None
 
    def qs(self, cmd: str):
        try:
            return self.q(cmd).strip('"')
        except Exception:
            return None
 
    def resp(self):
        """Responsivity (A/W) or None; short timeout because some firmware does not answer this query."""
        old = self.inst.timeout
        try:
            self.inst.timeout = 700
            v = self.qf("SENS:CORR:POW:PDIO:RESP?")
        finally:
            self.inst.timeout = old
        self.errors()
        return v if v is not None and v > 0 else None
 
    def errors(self) -> list:
        errs = []
        for _ in range(20):
            e = self.qs("SYST:ERR?")
            if not e or e.startswith("0") or e.startswith("+0"):
                break
            errs.append(e)
        return errs
 
    def write(self, cmd: str) -> list:
        self.inst.write(cmd)
        return self.errors()
 
    def state(self) -> dict:
        auto, avg = self.qf("SENS:POW:RANG:AUTO?"), self.qf("SENS:AVER:COUN?")
        st = dict(
            sensor=(self.qs("SYST:SENS:IDN?") or "").replace('"', ""),
            config=self.qs("CONF?"),
            unit=self.qs("SENS:POW:UNIT?"),
            wavelength_nm=self.qf("SENS:CORR:WAV?"),
            wavelength_range_nm=(self.qf("SENS:CORR:WAV? MIN"), self.qf("SENS:CORR:WAV? MAX")),
            responsivity_a_w=self.resp(),
            attenuation_db=self.qf("SENS:CORR:LOSS:INP:MAGN?"),
            auto_range=None if auto is None else bool(auto),
            range_upper_w=self.qf("SENS:POW:RANG:UPP?"),
            averaging=None if avg is None else int(avg),
            zero_offset=self.qf("SENS:CORR:COLL:ZERO:MAGN?"),
            bandwidth_low=self.qf("INP:PDI:FILT:LPAS:STAT?"),
            beam_diameter_mm=self.qf("SENS:CORR:BEAM?"),
        )
        self.errors()
        return st
 
    def readings(self, n: int = 8) -> dict:
        """n x READ?, converted to watts when the meter is in power mode."""
        cfg = (self.qs("CONF?") or "").upper()
        unit = (self.qs("SENS:POW:UNIT?") or "W").upper()
        vals, raw = [], []
        for _ in range(n):
            try:
                v = float(self.q("READ?"))
            except Exception as e:
                return dict(error=str(e))
            raw.append(v)
            if cfg.startswith("POW") and unit.startswith("DBM"):
                v = 1e-3 * 10 ** (v / 10)
            vals.append(v)
        rng = self.qf("SENS:POW:RANG:UPP?")
        mean = statistics.fmean(vals)
        sd = statistics.stdev(vals) if len(vals) > 1 else 0.0
        return dict(mean=mean, sd=sd, se=sd / math.sqrt(len(vals)), raw=raw, config=cfg, unit=unit, range=rng,
                    power_mode=cfg.startswith("POW"),
                    saturated=bool(rng and cfg.startswith("POW") and mean >= 0.95 * rng))
 
 
def show(label: str, r: dict) -> None:
    if "error" in r:
        out(f"  {label:<38} READ? failed: {r['error']}")
        return
    if r["power_mode"]:
        extra = f"  noise {r['sd'] / r['mean'] * 100:.1f} %" if r["mean"] else ""
        sat = "  ** AT THE TOP OF THE RANGE (saturated) **" if r["saturated"] else ""
        unit = "" if r["unit"].startswith("W") else f"  (meter answers in {r['unit']}: raw {r['raw'][0]:g})"
        out(f"  {label:<38} {fmt_w(r['mean']):>12}{extra}{unit}{sat}")
    else:
        out(f"  {label:<38} {r['mean']:.4g} (meter is in '{r['config']}' mode, NOT power)")
 
 
def open_meter(address: str):
    """Same search and connection as the GUI: TLPMX driver or NI-VISA, exclusive access."""
    try:
        import ln_hardware as hw
    except ImportError:
        out("ln_hardware.py must be in the same folder as this script.")
        sys.exit(2)
    try:
        link = hw.open_meter_link(address, lambda m: out("  " + m))
    except hw.HardwareError as e:
        out(f"{e}")
        sys.exit(2)
    link.timeout = 5000
    return link
 
 
def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--opm", help="the power the OPM showed just before you closed it, e.g. 2.55uW or --opm=-25.9dBm")
    ap.add_argument("--wavelength", type=float, default=1550.0, help="wavelength the GUI uses (nm)")
    ap.add_argument("--averaging", type=int, default=10, help="averaging the GUI uses")
    ap.add_argument("--address", default=DEFAULT_ADDRESS)
    ap.add_argument("--no-restore", action="store_true", help="leave the GUI's settings in the meter")
    a = ap.parse_args()
 
    opm_w = None
    if a.opm:
        opm_w = parse_power(a.opm)
    elif sys.stdin.isatty():
        txt = input("Power the OPM showed (e.g. 2.55uW), or Enter to skip: ").strip()
        opm_w = parse_power(txt) if txt else None
 
    out(f"Power meter diagnostic (PM100D2 / PM100D)  {datetime.now():%Y-%m-%d %H:%M:%S}")
    inst = open_meter(a.address)
    m = Meter(inst)
    out(f"Instrument: {m.qs('*IDN?')}")
    left = m.errors()
    if left:
        out(f"Errors left in the meter from before: {left}")
 
    s0 = m.state()
    out("\n1) Settings as the OPM left them")
    for k, v in s0.items():
        out(f"     {k:<20} {v}")
 
    results = []
    restore_errs = []
    try:
        out("\n2) Readings (light must not change while this runs)")
        r0 = m.readings()
        show("with the OPM's settings", r0)
        results.append(("OPM's settings", None, r0))
 
        wl0 = s0.get("wavelength_nm")
        steps = [
            ("power mode + unit W", ["CONF:POW", "SENS:POW:UNIT W"],
             not str(s0.get("config") or "POW").upper().startswith("POW") or str(s0.get("unit") or "W").upper() != "W"),
            (f"wavelength {a.wavelength:g} nm", [f"SENS:CORR:WAV {a.wavelength:g}"],
             wl0 is None or abs(wl0 - a.wavelength) > 0.5),
            ("auto-range ON", ["SENS:POW:RANG:AUTO ON"], s0.get("auto_range") is not True),
            (f"averaging {a.averaging}", [f"SENS:AVER:COUN {a.averaging}"], s0.get("averaging") != a.averaging),
        ]
        for label, cmds, changes in steps:
            if not changes:
                out(f"  + {label:<36} (already set like this, skipped)")
                continue
            errs = []
            for c in cmds:
                errs += m.write(c)
            time.sleep(0.3)
            r = m.readings()
            show("+ " + label, r)
            if errs:
                out(f"      the meter REJECTED this: {errs}")
            results.append((label, errs, r))
 
        out("\n3) Cross-check with the raw photocurrent")
        try:
            cur = statistics.fmean(float(m.q("MEAS:CURR?")) for _ in range(5))
            m.write("CONF:POW")
            resp = m.resp()                  # None on firmware that does not know this query (e.g. 2.6.0)
            att = m.qf("SENS:CORR:LOSS:INP:MAGN?") or 0.0
            p_last = results[-1][2].get("mean")
            out(f"     photocurrent {cur:.4g} A, responsivity "
                f"{'not readable on this firmware' if resp is None else f'{resp} A/W'} at "
                f"{m.qf('SENS:CORR:WAV?')} nm, attenuation setting {att:g} dB")
            if resp is None and p_last:
                out(f"     current / power = {cur / p_last:.4f} A/W (the responsivity the meter is using, "
                    "including the attenuation setting)")
            if resp:
                p_i = cur / resp
                out(f"     current / responsivity = {fmt_w(p_i)}")
                if p_last and p_i > 0:
                    ratio = p_last / p_i
                    out(f"     READ? / (current / responsivity) = {ratio:.3f}  ({10 * math.log10(ratio):+.2f} dB; "
                        f"should equal the attenuation setting {att:+g} dB)")
        except Exception as e:                                   # noqa: BLE001
            out(f"     cross-check failed: {e}")
            m.write("CONF:POW")
    finally:
        if not a.no_restore:
            restore_errs += m.write(f"SENS:CORR:WAV {round(s0['wavelength_nm'])}") if s0.get("wavelength_nm") else []
            restore_errs += m.write(f"SENS:AVER:COUN {s0['averaging']}") if s0.get("averaging") else []
            if s0.get("unit"):
                restore_errs += m.write(f"SENS:POW:UNIT {'DBM' if s0['unit'].upper().startswith('DBM') else 'W'}")
            if s0.get("auto_range") is False:
                restore_errs += m.write("SENS:POW:RANG:AUTO OFF")
                if s0.get("range_upper_w"):
                    restore_errs += m.write(f"SENS:POW:RANG:UPP {s0['range_upper_w']:g}")
            cfg = (s0.get("config") or "POW").upper()
            for key in ("POW", "CURR", "VOLT", "PDEN", "ENER", "EDEN", "FREQ"):
                if cfg.startswith(key):
                    restore_errs += m.write(f"CONF:{key}")
                    break
 
    # ---------------------------------------------------------------- verdict
    out("\n4) What this means")
    findings = 0
    base = results[0][2]
    if opm_w is not None and base.get("power_mode") and base.get("mean"):
        f = base["mean"] / opm_w
        if abs(math.log(f)) < math.log(1.15):
            out(f"  - With the OPM's own settings the meter reads {fmt_w(base['mean'])}, matching the OPM's "
                f"{fmt_w(opm_w)}. So the meter and the light are fine; look at the steps below.")
        else:
            findings += 1
            out(f"  - Even with the OPM's own settings the meter reads {fmt_w(base['mean'])}, but the OPM showed "
                f"{fmt_w(opm_w)} ({f:.2f}x). Either the light changed between the two readings (fibre moved, "
                "laser wavelength/scan changed, laser output changed), or the OPM applies a correction in its "
                "software that is not stored in the meter. Re-open the OPM now and compare again.")
    def significant(r1: dict, r2: dict) -> bool:
        d = abs(r2["mean"] - r1["mean"])
        return d > 0.15 * abs(r1["mean"]) and d > 4 * math.hypot(r1.get("se", 0.0), r2.get("se", 0.0))
 
    if not base.get("power_mode") and "mean" in base:
        nxt = next((r for _, _, r in results[1:] if r.get("power_mode") and r.get("mean")), None)
        if str(base.get("config", "")).upper().startswith("CURR"):
            findings += 1
            out(f"  - FOUND IT: the OPM leaves the meter measuring PHOTOCURRENT. In that mode the meter answers a "
                f"reading with the current in amps ({base['mean']:.4g} A), and a program that does not switch it "
                f"back to power shows that number as if it were watts ({fmt_w(base['mean'])}). That is the too-low "
                "reading the old GUI showed. The current GUI switches the meter to power (CONF:POW) on every "
                "connect" + (f", and then reads {fmt_w(nxt['mean'])}" + (
                    f" (the OPM showed {fmt_w(opm_w)})" if opm_w is not None else "") if nxt else "") + ".")
            if nxt:
                out(f"    The ratio current / power = {base['mean'] / nxt['mean']:.3f} A/W is the sensor's "
                    "responsivity at this wavelength.")
        else:
            findings += 1
            out(f"  - The OPM left the meter in '{base['config']}' mode (not power); a program that does not switch "
                "it back reads the wrong quantity. The current GUI switches it to power in W on every connect.")
    prev = base
    for label, errs, r in results[1:]:
        ok = all(x.get("mean") and x.get("power_mode") for x in (prev, r))
        if ok and significant(prev, r):
            f = r["mean"] / prev["mean"]
            findings += 1
            out(f"  - Setting '{label}' changed the reading {fmt_w(prev['mean'])} -> {fmt_w(r['mean'])} ({f:.2f}x).")
            if label.startswith("wavelength"):
                out(f"    The OPM had the meter at {s0.get('wavelength_nm')} nm (responsivity "
                    f"{s0.get('responsivity_a_w')} A/W). A photodiode's calibration depends on the wavelength, "
                    "so the same light reads differently. Use the laser's real wavelength in BOTH programs.")
            elif label.startswith("auto-range"):
                out("    The OPM had the meter on a manual range. If that range was too small the reading was "
                    "clipped (saturated); if it was too large the reading was coarse. Auto-range is correct "
                    "for alignment.")
            elif label.startswith("power mode"):
                out(f"    The meter was in mode '{s0.get('config')}' / unit '{s0.get('unit')}'. The GUI needs "
                    "power in W; the OPM converts this for display itself.")
            elif label.startswith("averaging"):
                out("    The reading depends on the averaging time, so the light is not steady: check that "
                    "the laser is not scanning (Wide Scan or the SC piezo scan) while aligning.")
        if r.get("mean") and r.get("power_mode"):
            prev = r
        if errs:
            findings += 1
            out(f"  - The meter rejected '{label}': {errs}")
    noisy = [(lbl, r) for lbl, _, r in results if r.get("mean") and r.get("power_mode") and r["sd"] > 0.05 * r["mean"]]
    if noisy:
        findings += 1
        out(f"  - The reading fluctuates by up to {max(r['sd'] / r['mean'] for _, r in noisy) * 100:.0f} % between "
            "consecutive readings: the light itself is changing (laser scanning? fibre vibrating?). "
            "Comparisons are less reliable until the light is steady.")
    if any(r.get("saturated") for _, _, r in results):
        findings += 1
        out("  - At least one reading was at the top of its range (saturated); see the ** marks above.")
    if s0.get("attenuation_db"):
        out(f"  - Note: a user attenuation of {s0['attenuation_db']:g} dB is stored in the meter, so all readings "
            f"(OPM and GUI) are multiplied by {10 ** (s0['attenuation_db'] / 10):.3g}.")
    if not findings:
        out("  - None of the GUI's settings changes the reading"
            + (", and it matches the OPM." if opm_w is not None else
               ". (Run with --opm <number the OPM showed> to compare with the OPM too.)")
            + " If the GUI still shows a different number, the GUI and the OPM were probably running at the same "
            "time and fighting over the meter (the new GUI locks the meter to prevent this), or the light changed "
            "between the two readings.")
    out("\n" + ("Restored the OPM's settings." if not a.no_restore else "Left the GUI's settings in the meter.")
        + (f"  (restore errors: {restore_errs})" if restore_errs else ""))
 
    try:
        inst.close()
    except Exception:
        pass
    path = HERE / f"pm_diagnose_{datetime.now():%Y%m%d_%H%M%S}.txt"
    try:
        path.write_text("\n".join(_lines) + "\n", encoding="utf-8")
        print(f"\nReport saved to {path}")
    except OSError:
        pass
    return 0
 
 
if __name__ == "__main__":
    sys.exit(main())
 