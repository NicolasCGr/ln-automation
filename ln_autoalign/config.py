"""
Settings for the lithium niobate auto-alignment scripts.
Edit the values in the first block before running anything.
All distances are in micrometres (um), powers in watts (W).
"""

# ---------------------------------------------------------------------------
# 1) EDIT THESE: hardware IDs
# ---------------------------------------------------------------------------
# KDC101 serial numbers (8 digits, start with "27"; printed on the controller
# label, or run 00_find_devices.py to list them).
X_SERIAL = "27258058"   # controller driving the X-axis Z825B
Y_SERIAL = "27258113"   # controller driving the Y-axis Z825B

# Set to -1 if you want "+x" / "+y" to mean the opposite physical direction.
X_SIGN = +1
Y_SIGN = +1

# PM100D VISA address. Leave as None to auto-detect the first Thorlabs meter.
# Example: "USB0::0x1313::0x8078::P0012345::INSTR"
PM_VISA_ADDRESS = None

# ---------------------------------------------------------------------------
# 2) Stage / motion settings
# ---------------------------------------------------------------------------
# Z825B: 512 encoder counts/rev x 67.49:1 gearhead on a 1 mm lead screw
# = 34,555 counts per mm -> 34.555 counts per um (~29 nm per count).
COUNTS_PER_UM = 34.55496

# Every move ends with a forward approach: when the target is behind the stage,
# the script goes this far past it and comes back forwards. Z825B backlash spec
# is <8 um, so 15 um gives margin. (The KDC101's own backlash correction is
# switched off while the scripts are connected and restored afterwards.)
BACKLASH_UM = 15.0

MAX_VELOCITY_UM_S = 500.0     # speed cap (Z825B max is ~2600 um/s)
ACCELERATION_UM_S2 = 1500.0   # only applied if the controller reports 0
POSITION_TOL_UM = 0.3         # how close to target counts as "arrived"
MOVE_TIMEOUT_S = 20.0

# Safety box: the scripts refuse to move further than this from where the
# stage was when the script started (does not include the backlash overshoot).
MAX_TRAVEL_UM = 100.0         # < half the 250 um coupler pitch, so it can't reach a neighbour

SETTLE_S = 0.05               # wait after each move before reading power

# ---------------------------------------------------------------------------
# 3) Power meter settings
# ---------------------------------------------------------------------------
PM_WAVELENGTH_NM = 1550
PM_AVERAGES = 10              # PM100D: ~3 ms per sample -> ~30 ms per reading

# ---------------------------------------------------------------------------
# 4) Peak-search settings
# ---------------------------------------------------------------------------
# Above this the beam is coupling into a device ("in the general area").
FOUND_THRESHOLD_W = 1e-6

# Coarse spiral search (only runs if the starting power is below threshold).
COARSE_RADIUS_UM = 50.0
COARSE_STEP_UM = 4.0          # keep well under the >1 uW spot diameter (~20 um for fibre-to-grating)

# Fine search: alternating X then Y line scans, each pass narrower and finer.
# (half-width of the scan, step size) in um. Tuned for a fibre over a grating
# coupler (~10 um mode, -3 dB at roughly +/-4 um). For edge coupling into a
# waveguide facet you'd use tighter passes, e.g. (6, 1.0), (3, 0.5), (1.5, 0.25).
FINE_PASSES = [
    (16.0, 2.0),
    (8.0, 1.0),
    (4.0, 0.5),
]
