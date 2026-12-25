"""
Step 1a: check the software install and list connected hardware.
Close Kinesis and Optical Power Monitor first (only one program can hold a device).

    python 00_find_devices.py
"""
import platform
import struct
import sys

print(f"Python {platform.python_version()} ({struct.calcsize('P') * 8}-bit) on {platform.system()}")

# --- KDC101 motor controllers ----------------------------------------------
print("\n[1] Thorlabs Kinesis controllers (via pylablib)")
try:
    from pylablib.devices import Thorlabs
    devices = Thorlabs.list_kinesis_devices()
    if devices:
        for serial, desc in devices:
            print(f"    {serial}   {desc}")
        print("    -> copy the two serials into X_SERIAL / Y_SERIAL in config.py")
    else:
        print("    none found. Is each KDC101 powered and plugged in by USB, and Kinesis closed?")
except ImportError:
    print("    pylablib is not installed:  pip install pylablib")
except Exception as e:
    print(f"    error: {type(e).__name__}: {e}")
    if "ftd2xx" in str(e).lower() or "ft232" in str(e).lower():
        print("    -> FTDI D2XX driver DLL missing. Install Kinesis (or the FTDI D2XX driver) and retry.")

# --- PM100D power meter ------------------------------------------------------
print("\n[2] VISA instruments (via pyvisa)")
try:
    import pyvisa
    try:
        rm = pyvisa.ResourceManager()
    except Exception as e:
        print(f"    could not start a VISA backend ({e}). Install NI-VISA, then retry.")
        sys.exit()
    print(f"    VISA library: {rm.visalib}")
    resources = rm.list_resources("?*::INSTR")
    if not resources:
        print("    no VISA instruments found")
    for res in resources:
        try:
            inst = rm.open_resource(res)
            inst.timeout = 2000
            idn = inst.query("*IDN?").strip()
            inst.close()
        except Exception as e:
            idn = f"(no *IDN? reply: {type(e).__name__})"
        tag = "   <- power meter" if "PM10" in idn.upper() else ""
        print(f"    {res}   {idn}{tag}")
    if not any("0x1313" in r.lower() for r in resources):
        print("    No Thorlabs (0x1313) device listed. Close Optical Power Monitor; if it still")
        print("    doesn't show, use Thorlabs' 'Power Meter Driver Switcher' to set the PM100D")
        print("    to the 'PM100D (NI-VISA)' driver, then unplug/replug it.")
except ImportError:
    print("    pyvisa is not installed:  pip install pyvisa")
