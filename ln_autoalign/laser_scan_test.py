"""
Run one Wide Scan of the CTL wavelength (default 1510 -> 1630 nm) on the TOPTICA DLC pro
and save the Wide Scan data to test.csv.
 
test.csv holds the same data as TOPAS's Wide Scan graph (right-click > Export data): one
column for the graph's X axis (e.g. CTL Wavelength) and one for each graph trace (recorder
channel 1 and channel 2), labelled with the names and units the graph shows. Nothing else is
added. A channel set to "none" in TOPAS is left out.
 
Before the scan it makes sure Current Control (CC) and Piezo Control (PC) are enabled and
that the Wide Scan X-axis is the CTL wavelength. Speed and recorder channels come from
TOPAS. It does not change the diode current set point (300 mA) or the piezo voltages, and it
can't switch emission on (that's the key / emission button on the DLC pro).
 
    py -3.12 laser_scan_test.py --info                         # connect + print settings only
    py -3.12 laser_scan_test.py                                # 1510-1630 nm scan -> test.csv
    py -3.12 laser_scan_test.py --export-only                  # no scan: save what the
                                                                    # Wide Scan graph shows now
    py -3.12 laser_scan_test.py --usb COM5                     # same, over USB instead of Ethernet
    py -3.12 laser_scan_test.py --begin 1540 --end 1560 --speed 2   # other range/speed
    py -3.12 laser_scan_test.py --sc-off                      # pause the piezo scan (SC) during it
 
--host accepts the DLC pro's IP address or its hostname (factory default DLC_PRO_<serial>);
the SDK uses the command port, 1998. Over Ethernet TOPAS can stay open. Over USB, close
TOPAS first. Ctrl+C stops the scan.
"""
import argparse
import csv
import socket
import sys
import time
 
import serial
 
# Newest firmware module in the SDK; parameter names are shared across 3.x firmware.
from toptica.lasersdk.dlcpro.v3_3_3 import (DLCpro, NetworkConnection, SerialConnection,
                                            DecopError, DeviceNotFoundError)
from toptica.lasersdk.client import DeviceTimeoutError
from toptica.lasersdk.utils.dlcpro import extract_float_arrays
 
DLC_HOST = "192.168.0.10"   # the lab DLC pro (command port 1998); --host overrides it
CHUNK = 1024         # samples per download request (same as TOPTICA's own example)
EXCEL_MAX_ROWS = 1048576
SCAN_BEGIN_NM = 1510.0
SCAN_END_NM = 1630.0
CTL_WAVELENGTH_SIGNAL = 78   # Wide Scan X-axis "CTL Set Wavelength" (nm), as this DLC pro reports
 
ap = argparse.ArgumentParser()
ap.add_argument("--host", default=DLC_HOST, help="DLC pro IP address or hostname (Ethernet)")
ap.add_argument("--usb", help="COM port of the DLC pro (USB), e.g. COM5")
ap.add_argument("--info", action="store_true", help="only print status and settings")
ap.add_argument("--export-only", action="store_true",
                help="don't scan; just save the data currently on the Wide Scan graph")
ap.add_argument("--out", default="test.csv")
ap.add_argument("--begin", type=float, default=SCAN_BEGIN_NM, help="scan start, nm")
ap.add_argument("--end", type=float, default=SCAN_END_NM, help="scan end, nm")
ap.add_argument("--speed", type=float, help="scan speed in nm/s (default: TOPAS setting)")
ap.add_argument("--sc-off", action="store_true",
                help="disable the piezo scan generator (SC) during the wide scan, restore after")
ap.add_argument("--yes", action="store_true", help="don't ask for confirmation")
args = ap.parse_args()
 
if args.usb:
    conn = SerialConnection(args.usb)
elif args.host:
    conn = NetworkConnection(args.host)
else:
    sys.exit("Give --host <IP or hostname> (Ethernet) or --usb <COMx>.")
 
 
def safe(param, default="n/a"):
    """Read a parameter, returning `default` if this firmware doesn't have it."""
    try:
        return param.get()
    except Exception:
        return default
 
 
def print_settings(dlc):
    laser, ws, rec = dlc.laser1, dlc.laser1.wide_scan, dlc.laser1.recorder
    unit = safe(ws.value_unit, "")
    print(f"{safe(dlc.system_model)}  S/N {safe(dlc.serial_number)}  "
          f"firmware {safe(dlc.fw_ver)}  label '{safe(dlc.system_label)}'")
    print(f"  health: {safe(dlc.system_health_txt)}   emission: {safe(dlc.emission)}")
    print(f"  laser1: {safe(laser.product_name)}   laser emission: {safe(laser.emission)}")
    print(f"  current control (CC): enabled {safe(laser.dl.cc.enabled)}, "
          f"set {safe(laser.dl.cc.current_set)} mA, actual {safe(laser.dl.cc.current_act)} mA")
    print(f"  piezo control (PC):   enabled {safe(laser.dl.pc.enabled)}, "
          f"set {safe(laser.dl.pc.voltage_set)} V, actual {safe(laser.dl.pc.voltage_act)} V")
    print(f"  CTL wavelength: set {safe(laser.ctl.wavelength_set)} nm, "
          f"actual {safe(laser.ctl.wavelength_act)} nm "
          f"(range {safe(laser.ctl.wavelength_min)}..{safe(laser.ctl.wavelength_max)} nm)")
    print(f"  piezo scan (SC): enabled {safe(laser.scan.enabled)}, "
          f"amplitude {safe(laser.scan.amplitude)}, offset {safe(laser.scan.offset)}, "
          f"frequency {safe(laser.scan.frequency)} Hz")
    print("  Wide Scan:")
    print(f"    state: {safe(ws.state_txt)}  (code {safe(ws.state)})")
    print(f"    scanned signal id: {safe(ws.output_channel)}   unit: {unit}")
    print(f"    begin {safe(ws.scan_begin)} {unit}, end {safe(ws.scan_end)} {unit}, "
          f"speed {safe(ws.speed)} {unit}/s, expected duration {safe(ws.duration)} s")
    print(f"    shape {safe(ws.shape)} (0 sawtooth, 1 triangle), "
          f"repeat (continuous) {safe(ws.continuous_mode)}, "
          f"return to set value at end {safe(ws.restore_on_end)}")
    print(f"    recorder step {safe(ws.recorder_stepsize)} {unit}, "
          f"expected memory {safe(ws.memory_size)} bytes")
    print("  Recorder channels (what gets saved):")
    for label, ch in (("x", rec.data.channelx), ("channel 1", rec.data.channel1),
                      ("channel 2", rec.data.channel2)):
        print(f"    {label:9s}: {safe(ch.name)} ({safe(ch.unit)})  [signal id {safe(ch.signal)}]")
 
 
def run_scan(dlc):
    laser = dlc.laser1
    ws = laser.wide_scan
    if ws.state.get() != 0 and "idle" not in str(safe(ws.state_txt, "")).lower():
        print(f"Note: wide scan state is '{safe(ws.state_txt)}' before starting.")
 
    # Clamp the requested range to what this CTL can reach.
    wl_min, wl_max = laser.ctl.wavelength_min.get(), laser.ctl.wavelength_max.get()
    begin, end = max(args.begin, wl_min), min(args.end, wl_max)
    if (begin, end) != (args.begin, args.end):
        print(f"Requested {args.begin}-{args.end} nm; this CTL covers {wl_min}-{wl_max} nm, "
              f"so scanning {begin}-{end} nm.")
    if begin >= end:
        sys.exit("Scan range is empty after clamping to the laser's limits.")
 
    sc_on = bool(safe(laser.scan.enabled, False))
    print(f"\nPlan: enable CC + PC, scan CTL wavelength {begin} -> {end} nm"
          + (f" at {args.speed} nm/s" if args.speed else f" at the TOPAS speed ({safe(ws.speed)} nm/s)")
          + (", piezo scan (SC) paused" if args.sc_off and sc_on else ""))
    if sc_on and not args.sc_off:
        print("Note: the piezo scan (SC) is enabled and will keep sweeping the piezo during the wide "
              "scan. Use --sc-off to pause it for the scan.")
    if not args.yes:
        input("Press Enter to go ahead (Ctrl+C to cancel)... ")
 
    # Current control and piezo control on (left on afterwards, as in normal operation).
    for label, drv in (("current control (CC)", laser.dl.cc), ("piezo control (PC)", laser.dl.pc)):
        if not drv.enabled.get():
            print(f"Enabling {label}")
            drv.enabled.set(True)
    time.sleep(2)
    if not dlc.emission.get() or not safe(laser.emission, True):
        sys.exit("Laser emission is still OFF after enabling CC. Check the key switch and the "
                 "emission button on the DLC pro, then rerun.")
    print(f"CC {laser.dl.cc.current_act.get():.1f} mA, PC {laser.dl.pc.voltage_act.get():.2f} V")
 
    # Scan the CTL wavelength over the requested range.
    if ws.output_channel.get() != CTL_WAVELENGTH_SIGNAL:
        print(f"Setting the Wide Scan X-axis to CTL Set Wavelength (signal {CTL_WAVELENGTH_SIGNAL}, "
              f"was {ws.output_channel.get()})")
        ws.output_channel.set(CTL_WAVELENGTH_SIGNAL)
    ws.scan_begin.set(begin)
    ws.scan_end.set(end)
    if args.speed is not None:
        ws.speed.set(args.speed)
 
    # A single pass: switch off "repeat" for the run, restore afterwards.
    was_continuous = ws.continuous_mode.get()
    if was_continuous:
        ws.continuous_mode.set(False)
    if args.sc_off and sc_on:
        laser.scan.enabled.set(False)
 
    idle_state = ws.state.get()
    duration = float(safe(ws.duration, 0) or 0)
    timeout = 2 * duration + 120
    unit = safe(ws.value_unit, "")
    print(f"\nStarting wide scan {ws.scan_begin.get()} -> {ws.scan_end.get()} {unit} "
          f"(expected ~{duration:.0f} s)")
    t0 = time.time()
    ws.start()
    try:
        # Wait for the scan to become active, then for it to return to the idle state.
        started = False
        last_print = 0.0
        while True:
            time.sleep(0.5)
            state = ws.state.get()
            progress = safe(ws.progress, 0)
            if not started and (state != idle_state or (progress or 0) > 0):
                started = True
            if started and state == idle_state:
                break
            if not started and time.time() - t0 > 20:
                raise RuntimeError(f"wide scan never started (state: {safe(ws.state_txt)})")
            if time.time() - t0 > timeout:
                ws.stop()
                raise RuntimeError("wide scan took much longer than expected; stopped it")
            if time.time() - last_print > 2:
                print(f"  {safe(ws.state_txt):>20s}  {progress} %  "
                      f"{safe(ws.remaining_time, '?')} s left  "
                      f"value {safe(ws.value_act)} {unit}")
                last_print = time.time()
    except KeyboardInterrupt:
        print("\nStopping wide scan.")
        ws.stop()
        time.sleep(1)
    finally:
        if was_continuous:
            ws.continuous_mode.set(True)
        if args.sc_off and sc_on:
            laser.scan.enabled.set(True)
    print(f"Scan finished after {time.time() - t0:.0f} s")
 
 
def download_and_save(dlc, path):
    """Save the Wide Scan graph's data (recorder X axis, channel 1, channel 2) to `path`."""
    ws = dlc.laser1.wide_scan
    data = dlc.laser1.recorder.data
    if args.export_only and ws.state.get() != 0 and "idle" not in str(safe(ws.state_txt, "")).lower():
        print(f"Note: the wide scan is '{safe(ws.state_txt)}', so the data may be incomplete.")
    n = data.recorded_sample_count.get()
    if n <= 0:
        sys.exit("The Wide Scan graph has no data. Check that a scan actually ran.")
 
    def label(ch, fallback):
        name, unit = safe(ch.name, fallback) or fallback, safe(ch.unit, "")
        return f"{name} ({unit})" if unit else name
 
    names = {"x": label(data.channelx, "x"), "y": label(data.channel1, "channel 1"),
             "Y": label(data.channel2, "channel 2")}
    print(f"Downloading {n} samples...")
    cols = {"x": [], "y": [], "Y": []}
    index = 0
    while index < n:
        block = extract_float_arrays("xyY", data.get_data(index, min(CHUNK, n - index)))
        got = len(block.get("x", []))
        if got == 0:
            break
        for key in cols:
            cols[key].extend(block.get(key, []))
        index += got
        if (index // CHUNK) % 200 == 0:
            print(f"  {index}/{n}")
 
    # Only the columns the graph has: a channel set to "none" sends no data and is left out.
    present = [k for k in ("x", "y", "Y") if cols[k] and len(cols[k]) == len(cols["x"])]
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow([names[k] for k in present])
        for i in range(len(cols["x"])):
            # values arrive as 32-bit floats (~7-8 significant digits); don't print float noise
            w.writerow([f"{cols[k][i]:.8g}" for k in present])
    print(f"Saved {len(cols['x'])} rows to {path}  (columns: "
          f"{', '.join(names[k] for k in present)})")
    if len(cols["x"]) + 1 > EXCEL_MAX_ROWS:
        print(f"  Note: that's more rows than Excel can open ({EXCEL_MAX_ROWS:,}); Excel will show "
              "only the first part. Python/MATLAB/Origin read the whole file.")
    if cols["x"]:
        print(f"  x range {min(cols['x']):.4f} .. {max(cols['x']):.4f}")
    for k in ("y", "Y"):
        if k in present:
            print(f"  {names[k]}: min {min(cols[k]):.6g}, max {max(cols[k]):.6g}")
 
 
try:
    with DLCpro(conn) as dlc:
        print_settings(dlc)
        if args.export_only:
            download_and_save(dlc, args.out)
        elif not args.info:
            run_scan(dlc)
            download_and_save(dlc, args.out)
except PermissionError as e:
    sys.exit(f"Couldn't write the output file ({e}). Is {args.out} open in Excel? Close it and rerun.")
except (DeviceNotFoundError, DeviceTimeoutError, ConnectionError, TimeoutError,
        socket.gaierror, serial.SerialException) as e:
    sys.exit(f"Could not talk to the DLC pro ({type(e).__name__}: {e}).\n"
             "Check the IP/hostname (TOPAS: Menu > Connection Settings) or COM port, "
             "and for USB close TOPAS first.")
except DecopError as e:
    sys.exit(f"DLC pro reported an error: {e}")
 