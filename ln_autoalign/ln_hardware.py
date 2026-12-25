"""
Hardware layer for the LN characterization GUI.

Everything that talks to an instrument lives here, so the GUI (ln_gui.py) never
imports pylablib / pyvisa / the Toptica SDK directly. Each instrument has a real
backend and a simulated one with the same interface (`python ln_gui.py --sim`).

Conventions come from automation-roadmap.md:
  * KDC101 + Z825B motors are driven with pylablib (Thorlabs.KinesisMotor). Homing is optional
    (Home motors on the Stage tab): it drives each actuator to its reverse limit switch and calls that
    end 0, so positions become absolute and moves past either end are refused. A homed K-Cube stays
    homed until it loses power, and connecting keeps its counter. An UN-homed one has its position
    counter re-labelled on connect to REFERENCE_UM = 12,500 um, the middle of the 25 mm travel (no
    motion), so it can move 12.5 mm either way before any controller software limit; the actuator's
    limit switches are then the only real ends.
  * Moves are plain direct moves with an explicit, slow velocity/acceleration.
    Backlash correction is OFF everywhere: the GUI no longer overshoots (v1 did), and
    the KDC101's own built-in backlash correction is set to 0 on connect (it made the
    left/down = negative moves overshoot and snap back). Every move samples its position
    and logs a warning if it ever goes past its target.
  * Power meter: Thorlabs PM100D2 (or PM100D) over SCPI, through Thorlabs' TLPMX driver or
    NI-VISA, opened exclusively and fully configured on connect (see ThorlabsPowerMeter).
  * Laser: toptica-lasersdk (DLCpro v3_3_3 module) on the command port; the scan is
    the laser1 Wide Scan, data read back from laser1.recorder.
  * Bias supply: Siglent SPD3303C over SCPI (USBTMC, pyvisa + NI-VISA), written one command at
    a time with a pause before each answer is read (Siglent's own advice). Connecting changes
    nothing; an output is only switched on after its voltage and current limit are sent and read
    back (see SiglentSupply).

Edit the CONFIG block below if serial numbers / IP / limits change.
"""
from __future__ import annotations

import json
import math
import random
import threading
import time
from dataclasses import dataclass
from pathlib import Path
import re
from typing import Callable, Dict, List, Optional

# =============================== CONFIG ====================================
STAGE_SERIALS = {"X": "27258058", "Y": "27258113"}   # KDC101 serial numbers
COUNTS_PER_UM = 34.555          # Z825B: 34,555 encoder counts / mm
TRAVEL_UM = 25000.0             # Z825B travel; its limit switches stop it at both ends
# Un-homed, the controller does not know where it really is. On connect the position counter of
# an un-homed K-Cube is re-labelled (no motion) to the MIDDLE of the travel: whatever software
# limits the KDC101 keeps (0 and 25 mm) are then 12.5 mm away in both directions, more than the
# 10 mm chip. GUI positions are then labels relative to the connect position, not absolute positions.
REFERENCE_UM = TRAVEL_UM / 2    # 12,500 um shown at connect (un-homed)
# Homing (Home motors, Stage tab): the KDC101 drives the actuator BACK to its reverse limit switch,
# backs off by its home offset and calls that 0 (Thorlabs: home location accuracy and homing
# repeatability +/-1 um). Positions are then absolute: 0 = the home end, up to ~25,000 um forward.
HOMED_MIN_UM = 0.0              # once homed, moves below this are refused (the reverse switch is just below)
HOMED_END_MARGIN_UM = 50.0      # ... and above TRAVEL_UM - this (the forward switch)
HOME_TIMEOUT_MIN_S = 60.0       # homing is given at least this long (more at a slow homing speed)
HOME_THEN_GO_TO_UM = TRAVEL_UM / 2   # after homing, both axes move here: the middle of the 25 mm travel
MAX_STEP_UM = 1000.0            # largest single jog the GUI accepts (guards against typos)
MAX_EXCURSION_UM = TRAVEL_UM    # only refuses a move further from the connect position than the
                                # whole travel (impossible anyway); the limit switches are the real ends
MOVE_TIMEOUT_S = 60.0           # minimum time allowed for one move

# Motion profile used for every move (lower = slower and smoother).
MOTOR_SPEED_MM_S = 0.5          # default max velocity
MOTOR_ACCEL_MM_S2 = 1.0         # default acceleration
MOTOR_SPEED_LIMIT_MM_S = 2.6    # Z825B maximum velocity
MOTOR_ACCEL_LIMIT_MM_S2 = 4.0   # Z825B maximum acceleration

# The KDC101 has its OWN backlash correction (stored in the K-Cube, set by Kinesis / the stage
# defaults): on every move in the negative direction it overshoots the target by this distance
# and then comes back forwards. That is the "jump and compensate back" on the left/down arrows.
# The GUI sets it to this value on every connect (0 = off: negative moves are direct, exactly
# like positive ones). It is not saved to the K-Cube's memory, so it is re-applied each connect.
CONTROLLER_BACKLASH_UM = 0.0
OVERSHOOT_WARN_UM = 1.0         # log a warning if a move goes further than this past its target
ENDPOINT_WARN_UM = 1.0          # log a warning if a move ends further than this from its target

# Thorlabs power meter: PM100D2 / PM100D3 (USB PID 0x8099) or the older PM100D (0x8078).
# The meter is found automatically through Thorlabs' TLPMX driver (installed with the OPM;
# the PM100D2 uses it by default) or through NI-VISA (if the meter was switched to NI-VISA with
# Thorlabs' Driver Switcher). Leave PM_ADDRESS empty for automatic, or paste the exact resource
# string shown by the OPM / NI MAX, e.g. "USB0::0x1313::0x8099::P0012345::INSTR".
PM_ADDRESS = ""
PM_PIDS = {0x8099: "PM100D2/PM100D3", 0x8078: "PM100D", 0x8070: "PM100D", 0x8079: "PM100A",
           0x8072: "PM100USB", 0x807D: "PM400", 0x807E: "PM101", 0x80BB: "PM5020"}
PM_PREFERENCE = (0x8099, 0x8078, 0x8070)     # used in this order when several meters are connected
TLPMX_DLL_PATHS = (r"C:\Program Files\IVI Foundation\VISA\Win64\Bin\TLPMX_64.dll",
                   r"C:\Program Files (x86)\IVI Foundation\VISA\WinNT\Bin\TLPMX_32.dll")
PM_TIMEOUT_RECOVERY_S = 10.5    # PM100D2 manual: after a timeout send nothing for 10 s (its USB interface can lock up)
PM_INIT_SETTLE_S = 1.0          # wait after opening before the first command (as in all of Thorlabs' TLPMX examples)
PM_IN_USE_RECHECK_S = 2.0       # if the driver reports the meter in use, look again this often ...
PM_IN_USE_WAIT_S = 20.0         # ... for this long before giving up (a session that is closing can take ~10 s)
PM_QUERY_TIMEOUT_MS = 1500      # settings queries (connect, Meter info): a query the meter does not know gets NO answer
PM_QUERY_QUIET_S = 2.0          # after such a query timed out, pause this long before the next command
PM_UNSUPPORTED_FILE = Path(__file__).resolve().parent / "pm_unsupported.json"   # queries a meter did not answer
PM_SKIP_AFTER_MISSES = 2        # a settings query unanswered on this many connects in a row is not asked any more
PM_HARMLESS_ERRORS = (-213,)    # "Init ignored": a measurement was already running (the setting is still applied)
PM_WAVELENGTH_NM = 1550.0
PM_AVERAGING = 10               # SENS:AVER count (PM100D2: 1 ms each; old PM100D: ~3 ms each)

# Siglent SPD3303C DC supply (the bias supply). USBTMC through NI-VISA (pyvisa), the same route
# EasyPowerX uses, so EasyPowerX must be CLOSED while the GUI has the supply. Leave SUPPLY_ADDRESS
# empty to find it automatically (USB VID 0x0483, PID 0x7540), or paste the resource string NI MAX
# shows, e.g. "USB0::0x0483::0x7540::SPD3EDCD3R1594::INSTR".
SUPPLY_ADDRESS = ""
SUPPLY_USB_IDS = ((0x0483, 0x7540),)  # (vendor, product) of the SPD3303C / SPD3303X(-E)
SUPPLY_CHANNELS = ("CH1", "CH2")      # the programmable outputs (CH3 is the fixed 2.5/3.3/5 V one)
SUPPLY_MAX_V = 10.0             # the GUI refuses to set more than this (the SPD3303C itself goes to 32 V)
SUPPLY_MAX_A = 3.2              # SPD3303C current-limit range per channel
SUPPLY_CMD_GAP_S = 0.10         # Siglent: pause between writing a query and reading its answer, and between commands
SUPPLY_TIMEOUT_MS = 2000
SUPPLY_SET_TOL = 0.011          # a setting read back must match within this (SPD3303C resolution: 10 mV / 10 mA)
SUPPLY_V_TOL = 0.05             # bias check: measured voltage within max(this, 1 % of the setting) of the setting
SUPPLY_POLL_S = 3.0             # live readback period in the GUI (light: status + only the channels that are ON)
SUPPLY_RETRY_MAX_S = 15.0       # if the supply stops answering, the GUI keeps retrying at least this often

LASER_HOST = "192.168.0.10"     # DLC pro
LASER_COMMAND_PORT = 1998
LASER_MONITOR_PORT = 1999
CTL_MIN_NM, CTL_MAX_NM = 1510.0, 1630.0
# A scan is saved exactly like TOPAS's Wide Scan graph -> right-click -> "Export data": every
# recorded sample (about 2 million rows for 1510-1630 nm), header row with the laser's channel
# names in quotes, ";" after every value, Windows line endings, 8 significant digits.
# These names are only used if the laser does not report its own.
CSV_COLUMNS = ("CTL Set Wavelength (nm)", "Fine In 1 (V)", "Fine In 2 (V)")
# Photodetectors on the DLC pro's analog inputs. Every Wide Scan records both: recorder channel 1 ->
# CSV column 2, channel 2 -> column 3. (detector number, input name, SDK name under dlc.io, recorder
# signal code). Signal codes from TOPTICA's DLC pro FAQ: None -3, Fine In 1 0, Fine In 2 1, Fast In 3 2,
# Fast In 4 4. Before each scan the recorder channels are set to these inputs if they are not already.
DETECTOR_INPUTS = ((1, "Fine In 1", "fine_1", 0), (2, "Fine In 2", "fine_2", 1))
DLC_SIGNAL_NAMES = {-3: "None", 0: "Fine In 1", 1: "Fine In 2", 2: "Fast In 3", 4: "Fast In 4", 20: "Out A", 21: "Out B"}
DETECTOR_FLAT_V = 0.002         # a recorded detector that never changes more than this looks dark / unplugged (an
                                # unplugged Fine In 2 changed 0.4 mV in the real A0 scan; its detector 1 signal 9.5 mV)
DETECTOR_CLIP_FRAC = 0.01       # more than this fraction of samples exactly at the maximum looks clipped
# Wide Scan shape (laser1:wide-scan:shape): 0 = sawtooth (begin -> end once), 1 = triangle (begin -> end ->
# begin, both legs recorded). The laser keeps the last shape, so every scan sets it.
WIDE_SCAN_SAWTOOTH, WIDE_SCAN_TRIANGLE = 0, 1
RECORDER_CHUNK = 1024           # samples per recorder.data.get_data call (always accepted)
RECORDER_CHUNK_TRY = 8192       # tried first; if the laser refuses it, RECORDER_CHUNK is used
CSV_WRITE_CHUNK = 200_000       # rows formatted and written at a time

SIM_TIME_SCALE = 1.0            # <1 makes the simulated hardware faster (tests only)
SIM_CONTROLLER_BACKLASH_UM = 10.0   # what the simulated K-Cubes "come with" (switched off on connect)
SIM_ABS_START_UM = {"X": 7300.0, "Y": 16100.0}   # where the simulated actuators sit along their travel at first
SIM_HOME_VELOCITY_MM_S = 1.0        # simulated K-Cube homing settings
SIM_HOME_OFFSET_UM = 100.0
SIM_SCAN_POINTS = 200_000           # samples in a simulated recording (a real one has ~2 million)
SIM_DOWNLOAD_S = 20.0               # --sim: time the download "takes" (x SIM_TIME_SCALE)
SIM_DETECTOR_V_PER_W = (1.0e6, 0.02e6)   # --sim: detector 1 / 2 voltage per watt of coupled power (1 V per uW)
SIM_SUPPLY_LOAD_OHM = {"CH1": 1e9, "CH2": 1e9}   # simulated loads: on-chip electrodes draw ~no current
SIM_BIAS_CHANNEL = "CH1"            # in --sim this channel's voltage lowers the power reading (see SimWorld)
# ===========================================================================


class HardwareError(Exception):
    """Anything that went wrong talking to an instrument."""


class Aborted(HardwareError):
    """The user pressed Stop."""


LogFn = Callable[[str], None]
ProgressFn = Callable[[float, str], None]


class AnyEvent:
    """Looks like a threading.Event to code that only calls is_set(): set when any of `events` is."""

    def __init__(self, *events):
        self.events = events

    def is_set(self) -> bool:
        return any(e.is_set() for e in self.events)


# ------------------------------------------------------- simulated hardware --
class SimWorld:
    """Shared fake physics for --sim: a Gaussian coupling peak under a stage with backlash,
    read by a power meter that sees the laser's fluctuations: fast noise, a slow wander
    (correlated over ~2 s of readings) and occasional single-reading spikes, together a few
    hundred nW at a 60 uW peak, like the real setup. Lets the optimizer be tried and tested
    without hardware."""

    def __init__(self, seed: int = 0):
        self.rng = random.Random(seed)
        self.lock = threading.Lock()
        self.reset()

    def reset(self, peak_dx: float = 6.3, peak_dy: float = -4.4, width_um: float = 8.0,
              p0_w: float = 62e-6, noise_rel: float = 0.002, backlash_um: float = 4.0,
              drift_rel: float = 0.003, drift_corr: float = 0.98, spike_prob: float = 0.03,
              spike_rel: float = 0.02, noise_abs_w: float = 0.0, servo_err_counts: int = 2,
              skew: float = 0.0, peak_drift_um_s: tuple = (0.0, 0.0)) -> None:
        """servo_err_counts: a move ends 0..this many encoder counts short of its target (DC servo
        dead band). skew: the peak is (1-skew) as wide on its -X side as (1+skew) on its +X side.
        peak_drift_um_s: the coupling peak creeps this fast (um per second of real time)."""
        self.peak = (REFERENCE_UM + peak_dx, REFERENCE_UM + peak_dy)
        self.width_um, self.p0_w, self.noise_rel, self.backlash_um = width_um, p0_w, noise_rel, backlash_um
        self.drift_rel, self.drift_corr, self.spike_prob, self.spike_rel = drift_rel, drift_corr, spike_prob, spike_rel
        self.noise_abs_w = noise_abs_w
        self.servo_err_counts, self.skew, self.peak_drift_um_s = int(servo_err_counts), float(skew), tuple(peak_drift_um_s)
        self.t0 = time.monotonic()
        self.extra_peaks: List[tuple] = []                        # more samples: (x_um, y_um, peak_w)
        self.bias_v = 0.0                                         # set by SimSupply (SIM_BIAS_CHANNEL)
        self.drift = 0.0                                          # slow relative laser-power wander
        self.car = {"X": REFERENCE_UM, "Y": REFERENCE_UM}        # where the carriage really is

    def shift_frame(self, axis: str, delta_um: float) -> None:
        """The simulated counter of `axis` was re-labelled by delta_um (homing): move everything that is
        expressed in counter units with it, so nothing moves physically."""
        i = 0 if axis == "X" else 1
        with self.lock:
            self.car[axis] += delta_um
            self.peak = tuple(v + (delta_um if j == i else 0.0) for j, v in enumerate(self.peak))
            self.extra_peaks = [tuple(v + (delta_um if j == i else 0.0) for j, v in enumerate(e[:2])) + tuple(e[2:])
                                for e in self.extra_peaks]

    def move_encoder(self, axis: str, enc_um: float) -> None:
        """Play (dead-zone) model: the carriage only follows once the lash is taken up."""
        with self.lock:
            half = self.backlash_um / 2
            self.car[axis] = min(max(self.car[axis], enc_um - half), enc_um + half)

    def servo_error_counts(self) -> int:
        with self.lock:
            return self.rng.randint(0, self.servo_err_counts) if self.servo_err_counts > 0 else 0

    def _peak_w(self, x: float, y: float, p0: float) -> float:
        dx, dy = self.car["X"] - x, self.car["Y"] - y
        wx = self.width_um * (1 + self.skew if dx > 0 else 1 - self.skew)
        return p0 * math.exp(-(dx / wx) ** 2 - (dy / self.width_um) ** 2)

    def _creep(self) -> tuple:
        t = time.monotonic() - self.t0
        return self.peak_drift_um_s[0] * t, self.peak_drift_um_s[1] * t

    def transmission(self) -> float:
        """Simulated effect of the bias on the measured power: nothing below 3 V, then 6 dB per volt
        (3.8 V -> x0.33, 4.0 V -> x0.25). Made up; only there to exercise the row's bias search."""
        return 10 ** (-max(0.0, self.bias_v - 3.0) * 0.6)

    def true_power_w(self) -> float:
        cx, cy = self._creep() if any(self.peak_drift_um_s) else (0.0, 0.0)
        p = self._peak_w(self.peak[0] + cx, self.peak[1] + cy, self.p0_w)
        p += sum(self._peak_w(x, y, p0) for x, y, p0 in self.extra_peaks)
        return p * self.transmission()

    def setup_row(self, n: int = 9, pitch_um: float = 250.0, axis: str = "X", sign: int = 1,
                  damaged: tuple = (3,), peak_range_w: tuple = (2e-6, 4e-6), jitter_um: float = 3.0,
                  seed: int = 5) -> list:
        """A row of n samples `pitch_um` apart starting near the current carriage position; samples in
        `damaged` only give 40 nW. Returns [(x, y, peak_w)]."""
        rng = random.Random(seed)
        self.reset()
        out = []
        for k in range(n):
            along = sign * k * pitch_um
            x = self.car["X"] + (along if axis == "X" else 0.0) + rng.uniform(-jitter_um, jitter_um)
            y = self.car["Y"] + (along if axis == "Y" else 0.0) + rng.uniform(-jitter_um, jitter_um)
            out.append((x, y, 40e-9 if k in damaged else rng.uniform(*peak_range_w)))
        self.peak, self.p0_w = out[0][:2], out[0][2]
        self.extra_peaks = out[1:]
        return out

    def power_w(self) -> float:
        with self.lock:
            # Ornstein-Uhlenbeck wander with standard deviation drift_rel
            self.drift = self.drift * self.drift_corr + self.rng.gauss(0, self.drift_rel * math.sqrt(1 - self.drift_corr ** 2))
            rel = 1 + self.drift + self.rng.gauss(0, self.noise_rel)
            if self.rng.random() < self.spike_prob:
                rel += self.spike_rel * self.rng.uniform(0.5, 1.5)
            return self.true_power_w() * rel + self.rng.gauss(0, self.noise_abs_w) + 2e-9


sim_world = SimWorld()


# ------------------------------------------------------------------ motors --
class Axis:
    """One motorised axis (interface shared by the real and simulated axis)."""

    name: str
    serial: str = ""
    origin_um: float = REFERENCE_UM
    last_overshoot_um: float = 0.0            # how far the last move went past its target
    last_error_um: float = 0.0                # where the last move ended relative to its target
    _log: Optional[LogFn] = None
    speed_mm_s: float = MOTOR_SPEED_MM_S
    accel_mm_s2: float = MOTOR_ACCEL_MM_S2
    homed: bool = False                       # True: positions are absolute (0 = home end of the travel)

    def open(self, log: LogFn) -> None: ...
    def close(self) -> None: ...
    def position_um(self) -> float: ...
    def describe_motion(self) -> str: ...
    def _apply_motion(self, speed_mm_s: float, accel_mm_s2: float) -> None: ...
    def _goto_um(self, target_um: float, abort: threading.Event) -> None: ...

    def home(self, abort, log: LogFn, on_position: Optional[Callable[[float], None]] = None) -> None:
        """Drive to the reverse limit switch and make that end 0 (blocks until done)."""
        raise HardwareError(f"{self.name}: this axis cannot be homed")

    def travel_left_um(self) -> Optional[tuple]:
        """(room toward 0, room toward the far end) in um if homed, else None (the ends are unknown)."""
        if not self.homed:
            return None
        p = self.position_um()
        return p - HOMED_MIN_UM, TRAVEL_UM - HOMED_END_MARGIN_UM - p

    # -- shared logic ------------------------------------------------------
    def set_motion(self, speed_mm_s: float, accel_mm_s2: float) -> None:
        """Set the max velocity (mm/s) and acceleration (mm/s^2) used for the next moves."""
        speed = min(max(float(speed_mm_s), 0.005), MOTOR_SPEED_LIMIT_MM_S)
        accel = min(max(float(accel_mm_s2), 0.01), MOTOR_ACCEL_LIMIT_MM_S2)
        if (speed, accel) != (self.speed_mm_s, self.accel_mm_s2) or not getattr(self, "_motion_sent", False):
            self._apply_motion(speed, accel)
            self.speed_mm_s, self.accel_mm_s2 = speed, accel
            self._motion_sent = True

    def stop_reason(self) -> str:
        """Why the controller stopped, in words ("" if it does not say)."""
        return ""

    def _check_path(self, start: float, target: float, furthest: float, end: float, reason: str = "") -> None:
        """Record how far the move went past its target and warn if it overshot or missed."""
        direction = 1.0 if target >= start else -1.0
        furthest = max(furthest, end) if direction > 0 else min(furthest, end)
        self.last_overshoot_um = max(0.0, (furthest - target) * direction)
        self.last_error_um = end - target
        if self._log is None:
            return
        if self.last_overshoot_um > OVERSHOOT_WARN_UM:
            self._log(f"Motor {self.name}: WARNING the move went {self.last_overshoot_um:.1f} um past its target "
                      "before settling (if this happens only on left/down, the controller's backlash correction "
                      "is on again; otherwise lower the acceleration)")
        if abs(self.last_error_um) > ENDPOINT_WARN_UM:
            self._log(f"Motor {self.name}: WARNING the move ended {self.last_error_um:+.1f} um from its target"
                      + (f": the controller stopped it at {reason}" if reason else
                         " (the controller gave no reason: something may be blocking the stage)")
                      + (". Disconnect and Connect the motors again to re-centre the counter (no motion), "
                         "then carry on" if "SOFTWARE" in reason and not self.homed else ""))

    def _timeout_s(self, dist_um: float) -> float:
        return max(MOVE_TIMEOUT_S, 10.0 + 3.0 * dist_um / (self.speed_mm_s * 1000.0))

    def move_by_um(self, delta_um: float, abort: threading.Event) -> float:
        """Direct move by delta_um from where the encoder is now (+ = toward larger counter), for jogging.
        Returns the new position. (Each move can end a few counts off, so a long chain of these drifts:
        the optimizer and the row use move_to_um.)"""
        return self.move_to_um(self.position_um() + delta_um, abort)

    def move_to_um(self, target_um: float, abort: threading.Event) -> float:
        """Move to an absolute counter position (um). Returns the new position. Going back to the same
        target always ends at the same encoder count (+/- the servo's few counts), however many moves
        were made in between."""
        if self.homed:
            lo, hi = HOMED_MIN_UM, TRAVEL_UM - HOMED_END_MARGIN_UM
            if not lo - 2.0 <= target_um <= hi + 2.0:       # 2 um slack: a move ending a few counts short
                raise HardwareError(
                    f"{self.name}: move refused, {target_um:.1f} um is past the end of the actuator's travel "
                    f"(homed: {lo:.0f} to {hi:.0f} um, 0 = the home end)")
        elif abs(target_um - self.origin_um) > MAX_EXCURSION_UM:
            raise HardwareError(
                f"{self.name}: move refused, it would go {abs(target_um - self.origin_um):.0f} um from the "
                f"connect position, more than the actuator's whole {MAX_EXCURSION_UM:.0f} um travel")
        self._goto_um(target_um, abort)
        return self.position_um()


class Z825BAxis(Axis):
    """Thorlabs Z825B on a KDC101, driven directly over USB with pylablib."""

    def __init__(self, name: str, serial: str):
        self.name, self.serial = name, serial
        self._dev = None
        self._timeout_exc: type = TimeoutError
        self._motion_sent = False
        self._found_backlash_counts: Optional[int] = None   # put back on close

    def open(self, log: LogFn) -> None:
        try:
            from pylablib.devices import Thorlabs
        except ImportError as e:
            raise HardwareError("pylablib is not installed (py -3.12 -m pip install pylablib)") from e
        self._timeout_exc = Thorlabs.ThorlabsTimeoutError
        try:
            # "step" scale = raw encoder counts; we convert with our own COUNTS_PER_UM
            self._dev = Thorlabs.KinesisMotor(self.serial, scale="step")
            self.homed = self._read_homed()
            if not self.homed:
                # re-label the counter (no motion) so the un-homed stage has room both ways; a homed
                # controller keeps its counter (absolute position, 0 = home end)
                self._dev.set_position_reference(int(round(REFERENCE_UM * COUNTS_PER_UM)))
            try:
                log(f"Motor {self.name}: controller was set to {self.describe_motion()}")
            except Exception:
                pass
            self.set_motion(self.speed_mm_s, self.accel_mm_s2)       # slow, smooth profile
            self._disable_controller_backlash(log)
        except HardwareError:
            self.close()
            raise
        except Exception as e:
            self.close()
            raise HardwareError(
                f"{self.name} (S/N {self.serial}): could not open the KDC101 ({e}). "
                "Is the Kinesis GUI closed?") from e
        self._log = log
        self.origin_um = self.position_um()
        log(f"Motor {self.name}: now {self.describe_motion()}")
        reason = self.stop_reason()
        if reason:
            log(f"Motor {self.name}: NOTE it is sitting at {reason}. It cannot move further that way.")

    _STATUS_WORDS = (
        ("hw_bk_lim", "the REVERSE (-) LIMIT SWITCH: the actuator is at the end of its travel"),
        ("hw_fw_lim", "the FORWARD (+) LIMIT SWITCH: the actuator is at the end of its travel"),
        ("sw_bk_lim", "the controller's reverse (-) SOFTWARE limit"),
        ("sw_fw_lim", "the controller's forward (+) SOFTWARE limit"),
        ("motion_error", "a MOTION ERROR (the motor could not follow the move: blocked?)"),
        ("current_limit", "the motor CURRENT LIMIT (the stage is blocked or stiff?)"),
    )

    def _read_homed(self) -> bool:
        try:
            return bool(self._dev.is_homed())
        except Exception:                                  # noqa: BLE001 - treat as not homed
            return False

    def homing_parameters(self) -> dict:
        p = self._dev.get_homing_parameters()              # "step" scale: counts/s and counts
        return dict(direction=str(p.home_direction), switch=str(p.limit_switch),
                    velocity_mm_s=p.velocity / COUNTS_PER_UM / 1000.0, offset_um=p.offset_distance / COUNTS_PER_UM)

    def home(self, abort, log: LogFn, on_position: Optional[Callable[[float], None]] = None) -> None:
        dev = self._dev
        try:
            hp = self.homing_parameters()
        except Exception as e:                             # noqa: BLE001
            raise HardwareError(f"{self.name}: could not read the controller's homing settings ({e})") from e
        log(f"Motor {self.name}: homing (controller settings: {hp['direction']} to the {hp['switch']} limit switch "
            f"at {hp['velocity_mm_s']:.2f} mm/s, then {hp['offset_um']:.0f} um back off the switch) ...")
        if hp["direction"] not in ("reverse", "2") or hp["switch"] not in ("reverse", "1"):
            raise HardwareError(
                f"{self.name}: not homed: the controller is set to home {hp['direction']} to the {hp['switch']} "
                "limit switch; the GUI only homes to the REVERSE end (the Z825B default). Set the K-Cube's home "
                "direction and home limit switch back to reverse in Kinesis, close Kinesis and try again")
        v = hp["velocity_mm_s"]
        if v < 0.05:
            log(f"Motor {self.name}: NOTE the homing speed is only {v:.3f} mm/s: homing can take minutes")
        timeout = max(HOME_TIMEOUT_MIN_S, 20.0 + 1.5 * (TRAVEL_UM + abs(hp["offset_um"])) / (max(v, 0.01) * 1000.0))
        self.homed = False
        dev.home(sync=False, force=True)
        t0 = time.monotonic()
        seen, idle_since = False, None
        while True:
            try:
                st = set(dev.get_status())
            except Exception as e:                         # noqa: BLE001
                dev.stop(immediate=True)
                raise HardwareError(f"{self.name}: lost the controller while homing ({e})") from e
            now = time.monotonic()
            busy = bool(st & {"homing", "moving_fw", "moving_bk"})
            seen = seen or busy
            if on_position is not None:
                try:
                    on_position(self.position_um())
                except Exception:                          # noqa: BLE001
                    pass
            if not busy and "homed" in st and (seen or now - t0 > 3.0):
                break
            idle_since = None if busy else (idle_since or now)
            if not busy and "homed" not in st and idle_since is not None and \
                    ((seen and now - idle_since > 1.0) or now - t0 > 5.0):
                reason = self.stop_reason()
                raise HardwareError(f"{self.name}: homing " + ("stopped before it finished" if seen else "did not start")
                                    + (f" (the controller is at {reason})" if reason else "")
                                    + "; this axis is NOT homed")
            if abort.is_set():
                dev.stop(immediate=True)
                try:
                    dev.wait_move(timeout=2.0)
                except self._timeout_exc:
                    pass
                raise Aborted(f"{self.name}: homing stopped; this axis is NOT homed (positions stay relative)")
            if now - t0 > timeout:
                dev.stop(immediate=True)
                raise HardwareError(f"{self.name}: homing did not finish within {timeout:.0f} s; this axis is NOT homed")
            time.sleep(0.05)
        self.homed = True
        self.origin_um = self.position_um()
        log(f"Motor {self.name}: homed in {time.monotonic() - t0:.0f} s; now at {self.origin_um:.2f} um "
            f"(absolute: 0 = the home end, {TRAVEL_UM - self.origin_um:,.0f} um of travel forward)")

    def stop_reason(self) -> str:
        try:
            status = set(self._dev.get_status())
        except Exception:
            return ""
        return "; ".join(words for bit, words in self._STATUS_WORDS if bit in status)

    def _disable_controller_backlash(self, log: LogFn) -> None:
        """Set the KDC101's built-in backlash correction to CONTROLLER_BACKLASH_UM (0 = off) and verify it."""
        found = int(self._dev.get_gen_move_parameters().backlash_distance)
        before = found / COUNTS_PER_UM
        self._dev.setup_gen_move(backlash_distance=int(round(CONTROLLER_BACKLASH_UM * COUNTS_PER_UM)))
        self._found_backlash_counts = found
        after = self._dev.get_gen_move_parameters().backlash_distance / COUNTS_PER_UM
        if abs(after - CONTROLLER_BACKLASH_UM) > 0.1:
            raise HardwareError(
                f"{self.name}: could not switch off the controller's backlash correction "
                f"(it still reads {after:.2f} um); negative moves would overshoot")
        log(f"Motor {self.name}: controller backlash correction was {before:.2f} um, now {after:.2f} um "
            + ("(off: negative moves are direct)" if after == 0 else ""))

    def close(self) -> None:
        if self._dev is not None:
            try:
                if self._found_backlash_counts is not None:
                    # leave the K-Cube as we found it (Kinesis / old scripts expect their setting)
                    self._dev.setup_gen_move(backlash_distance=self._found_backlash_counts)
            except Exception:
                pass
            try:
                self._dev.close()
            finally:
                self._dev = None
                self._motion_sent = False
                self._found_backlash_counts = None

    def position_um(self) -> float:
        return self._dev.get_position() / COUNTS_PER_UM

    def describe_motion(self) -> str:
        p = self._dev.get_velocity_parameters()          # counts/s and counts/s^2 ("step" scale)
        return (f"max velocity {p.max_velocity / COUNTS_PER_UM / 1000:.3f} mm/s, "
                f"acceleration {p.acceleration / COUNTS_PER_UM / 1000:.3f} mm/s^2")

    def _apply_motion(self, speed_mm_s: float, accel_mm_s2: float) -> None:
        self._dev.setup_velocity(acceleration=int(round(accel_mm_s2 * 1000 * COUNTS_PER_UM)),
                                 max_velocity=int(round(speed_mm_s * 1000 * COUNTS_PER_UM)))

    def _goto_um(self, target_um: float, abort: threading.Event) -> None:
        dev = self._dev
        start = self.position_um()
        direction = 1.0 if target_um >= start else -1.0
        furthest = start                                   # furthest point reached in the direction of travel
        timeout = self._timeout_s(abs(target_um - start))
        tol_um = 3 / COUNTS_PER_UM                         # +/- 3 encoder counts counts as "arrived"
        dev.move_to(int(round(target_um * COUNTS_PER_UM)))
        t0 = time.monotonic()
        deadline = t0 + timeout
        seen_moving = False
        while True:
            try:
                dev.wait_move(timeout=0)                   # one status check, no waiting
                moving = False
            except self._timeout_exc:
                moving = True
            p = self.position_um()                         # sample the path (catches overshoot)
            furthest = max(furthest, p) if direction > 0 else min(furthest, p)
            seen_moving = seen_moving or moving
            # "not moving" only counts once the move has visibly started (or arrived): right after
            # the command the controller can still report the old, idle state
            if not moving and (seen_moving or abs(p - target_um) <= tol_um or time.monotonic() - t0 > 0.5):
                break
            if abort.is_set():
                dev.stop(immediate=True)
                try:
                    dev.wait_move(timeout=2.0)
                except self._timeout_exc:
                    pass
                raise Aborted(f"{self.name}: move stopped")
            if time.monotonic() > deadline:
                dev.stop(immediate=True)
                raise HardwareError(f"{self.name}: move timed out after {timeout:.0f} s")
            time.sleep(0.01)
        end = self.position_um()
        reason = self.stop_reason() if abs(end - target_um) > ENDPOINT_WARN_UM else ""
        self._check_path(start, target_um, furthest, end, reason)


class SimAxis(Axis):
    """Fake axis with the same interface; follows the same velocity/acceleration profile and
    models the K-Cube's backlash correction (found at SIM_CONTROLLER_BACKLASH_UM, set on open)."""

    def __init__(self, name: str, serial: str):
        self.name, self.serial = name, serial
        self._pos = 0.0
        self._offset = 0.0                    # counter minus the (hidden) position along the travel
        self._motion_sent = False
        self.controller_backlash_um = SIM_CONTROLLER_BACKLASH_UM

    def open(self, log: LogFn) -> None:
        # like a real K-Cube, the simulated controller stays homed (and keeps its counter) between connects
        st = _SIM_CONTROLLERS.setdefault(self.name, dict(homed=False, abs_um=SIM_ABS_START_UM.get(self.name, 10000.0)))
        self.homed = st["homed"]
        if self.homed:
            self._offset = 0.0
            self._pos = st["abs_um"]
        else:
            self._offset = REFERENCE_UM - st["abs_um"]
            self._pos = REFERENCE_UM
        self.origin_um = self._pos
        sim_world.car[self.name] = self._pos
        self.set_motion(self.speed_mm_s, self.accel_mm_s2)
        before, self.controller_backlash_um = self.controller_backlash_um, CONTROLLER_BACKLASH_UM
        self._log = log
        log(f"Motor {self.name} (SIMULATED): {self.describe_motion()}; controller backlash correction was "
            f"{before:.2f} um, now {self.controller_backlash_um:.2f} um")

    def close(self) -> None:
        self._motion_sent = False
        _SIM_CONTROLLERS[self.name] = dict(homed=self.homed, abs_um=self._pos - self._offset)

    def position_um(self) -> float:
        return self._pos

    def home(self, abort, log: LogFn, on_position: Optional[Callable[[float], None]] = None) -> None:
        log(f"Motor {self.name} (SIMULATED): homing (controller settings: reverse to the reverse limit switch at "
            f"{SIM_HOME_VELOCITY_MM_S:.2f} mm/s, then {SIM_HOME_OFFSET_UM:.0f} um back off the switch) ...")
        self.homed = False
        t0, speed = time.monotonic(), self.speed_mm_s
        try:
            self.speed_mm_s = SIM_HOME_VELOCITY_MM_S
            for target in (self._offset - SIM_HOME_OFFSET_UM, self._offset):   # the switch, then the 0 point
                self._segment(target, abort, on_position)
        except Aborted:
            raise Aborted(f"{self.name}: homing stopped; this axis is NOT homed (positions stay relative)") from None
        finally:
            self.speed_mm_s = speed
        delta = -self._offset                                 # the counter is re-labelled to 0 here
        sim_world.shift_frame(self.name, delta)
        self._pos, self._offset = self._pos + delta, 0.0
        self.homed = True
        self.origin_um = self._pos
        log(f"Motor {self.name}: homed in {time.monotonic() - t0:.0f} s; now at {self._pos:.2f} um "
            f"(absolute: 0 = the home end, {TRAVEL_UM - self._pos:,.0f} um of travel forward)")

    def describe_motion(self) -> str:
        return f"max velocity {self.speed_mm_s:.3f} mm/s, acceleration {self.accel_mm_s2:.3f} mm/s^2"

    def _apply_motion(self, speed_mm_s: float, accel_mm_s2: float) -> None:
        pass

    def _segment(self, target_um: float, abort, on_position: Optional[Callable[[float], None]] = None) -> None:
        start, dist = self._pos, abs(target_um - self._pos)
        v, a = self.speed_mm_s * 1000.0, self.accel_mm_s2 * 1000.0           # um/s, um/s^2
        duration = (dist / v + v / a if dist > v * v / a else 2 * math.sqrt(dist / a)) * SIM_TIME_SCALE
        t0 = time.monotonic()
        while (frac := (time.monotonic() - t0) / max(duration, 1e-6)) < 1.0:
            if abort.is_set():
                self._pos = start + (target_um - start) * frac
                sim_world.move_encoder(self.name, self._pos)
                raise Aborted(f"{self.name}: move stopped")
            if on_position is not None:
                on_position(start + (target_um - start) * frac)
            time.sleep(0.005)
        self._pos = target_um
        sim_world.move_encoder(self.name, target_um)

    def _goto_um(self, target_um: float, abort: threading.Event) -> None:
        start = self._pos
        furthest = start
        # like the K-Cube: the target is a whole encoder count, and the servo settles a few counts short
        direction = 1 if target_um >= start else -1
        counts = round(target_um * COUNTS_PER_UM) - direction * sim_world.servo_error_counts()
        end_um = counts / COUNTS_PER_UM
        if target_um < start and self.controller_backlash_um > 0:     # what the K-Cube does on negative moves
            self._segment(end_um - self.controller_backlash_um, abort)
            furthest = self._pos
        self._segment(end_um, abort)
        self._check_path(start, target_um, furthest, self._pos)


_SIM_CONTROLLERS: Dict[str, dict] = {}      # simulated K-Cube state that survives Disconnect / Connect


def sim_power_cycle() -> None:
    """Simulated K-Cubes lose their homing and position (as if switched off and on). Tests only."""
    _SIM_CONTROLLERS.clear()


def make_axes(sim: bool) -> Dict[str, Axis]:
    cls = SimAxis if sim else Z825BAxis
    return {n: cls(n, s) for n, s in STAGE_SERIALS.items()}


# ------------------------------------------------------------- power meter --
def describe_meter_state(st: dict) -> str:
    """One line describing the meter settings that change the displayed power."""
    if not st:
        return ""
    parts = []
    if st.get("sensor"):
        parts.append(st["sensor"])
    if st.get("wavelength_nm") is not None:
        parts.append(f"{st['wavelength_nm']:g} nm")
    if st.get("responsivity_a_w") is not None:
        parts.append(f"R {st['responsivity_a_w']:.3f} A/W")
    if st.get("attenuation_db") is not None:
        parts.append(f"atten. {st['attenuation_db']:g} dB")
    if st.get("auto_range") is not None:
        rng = st.get("range_w")
        parts.append(("auto-range" if st["auto_range"] else "MANUAL range")
                     + (f" (<= {rng:.3g} W)" if rng is not None else ""))
    if st.get("averaging") is not None:
        ms = st.get("avg_ms_per_count")
        parts.append(f"avg {st['averaging']}" + (f" (~{st['averaging'] * ms:g} ms)" if ms else ""))
    if st.get("config") and not str(st["config"]).upper().startswith("POW"):
        parts.append(f"mode {st['config']}")
    if st.get("unit") and str(st["unit"]).upper() != "W":
        parts.append(f"unit {st['unit']}")
    return " | ".join(parts)


class PowerMeter:
    """Interface for an optical power meter. Readings are in watts."""

    state: dict = {}

    def open(self, log: LogFn, wavelength_nm: float, averaging: int) -> None: ...
    def close(self) -> None: ...
    def set_wavelength_nm(self, nm: float) -> None: ...
    def set_averaging(self, n: int) -> None: ...
    def read_w(self) -> float: ...
    def read_state(self) -> dict: return dict(self.state)

    def summary(self) -> str:
        return describe_meter_state(self.state)


def _pid_of(resource: str) -> Optional[int]:
    m = re.search(r"::0x1313::(0x[0-9a-fA-F]+)::", resource or "")
    return int(m.group(1), 16) if m else None


def _is_timeout(exc: Exception) -> bool:
    t = str(exc)
    return "TMO" in t or "imeout" in t or "-1073807339" in t or "0xbfff0015" in t.lower()


class _VisaLink:
    """A meter reached through pyvisa + NI-VISA (meter switched to the NI-VISA driver)."""
    via = "NI-VISA"

    def __init__(self, rm, res, resource: str):
        self._rm, self._res, self.resource = rm, res, resource
        res.read_termination = "\n"
        res.write_termination = "\n"

    @property
    def timeout(self) -> int:
        return int(self._res.timeout)

    @timeout.setter
    def timeout(self, ms: int) -> None:
        self._res.timeout = ms

    def write(self, cmd: str) -> None:
        self._res.write(cmd)

    def query(self, cmd: str) -> str:
        return self._res.query(cmd)

    def close(self) -> None:
        for obj in (self._res, self._rm):
            try:
                obj.close()
            except Exception:
                pass


class _TlpmxLink:
    """A meter reached through Thorlabs' TLPMX driver (TLPMX_64.dll, installed with the OPM; the
    PM100D2's default driver). SCPI text goes through TLPMX_writeRaw / TLPMX_readRaw, so the same
    commands work as over NI-VISA. Calls follow Thorlabs' own PM_WriteReadRaw.py example."""
    via = "Thorlabs TLPMX driver"

    def __init__(self, dll, resource: str):
        from ctypes import byref, c_long, c_uint16
        self._dll, self.resource = dll, resource
        self._s = c_long(0)
        st = dll.TLPMX_init(resource.encode("ascii"), c_uint16(1), c_uint16(0), byref(self._s))
        if st < 0:
            raise HardwareError(f"could not open {resource} through the TLPMX driver ({self._message(st)}). "
                                "Close the Thorlabs OPM software and try again.")
        self._timeout = 5000
        try:
            self.timeout = 5000
        except Exception:
            self.close()                                 # never leave a half-opened session holding the meter
            raise

    def _message(self, status: int) -> str:
        from ctypes import c_int, create_string_buffer
        buf = create_string_buffer(1024)
        try:
            self._dll.TLPMX_errorMessage(self._s, c_int(status), buf)
            text = buf.value.decode("ascii", "replace").strip()
        except Exception:
            text = ""
        return f"{text or 'error'} [{status & 0xFFFFFFFF:#010x}]"

    def _check(self, status: int, what: str) -> None:
        if status < 0:
            raise HardwareError(f"TLPMX {what} failed: {self._message(status)}")

    @property
    def timeout(self) -> int:
        return self._timeout

    @timeout.setter
    def timeout(self, ms: int) -> None:
        from ctypes import c_uint32
        self._check(self._dll.TLPMX_setTimeoutValue(self._s, c_uint32(int(ms))), "set timeout")
        self._timeout = int(ms)

    def write(self, cmd: str) -> None:
        from ctypes import c_char_p
        self._check(self._dll.TLPMX_writeRaw(self._s, c_char_p(cmd.encode("ascii"))), f"write '{cmd}'")

    def read(self) -> str:
        from ctypes import byref, c_uint32, create_string_buffer
        size = 4096
        buf, n = create_string_buffer(size), c_uint32(0)
        self._check(self._dll.TLPMX_readRaw(self._s, buf, c_uint32(size), byref(n)), "read")
        return buf.raw[:n.value].decode("ascii", "replace")

    def query(self, cmd: str) -> str:
        self.write(cmd)
        return self.read()

    def close(self) -> None:
        try:
            self._dll.TLPMX_close(self._s)
        except Exception:
            pass


def _load_tlpmx():
    """TLPMX_64.dll from the OPM installation, or None (not Windows / OPM not installed)."""
    import ctypes
    for path in TLPMX_DLL_PATHS:
        if Path(path).exists():
            try:
                return ctypes.cdll.LoadLibrary(path)
            except OSError:
                continue
    return None


def find_power_meters(log: LogFn) -> List[dict]:
    """All Thorlabs power meters visible through the TLPMX driver and through NI-VISA."""
    from ctypes import byref, c_int16, c_long, c_uint32, create_string_buffer
    found: List[dict] = []
    dll = _load_tlpmx()
    if dll is not None:
        try:
            count = c_uint32(0)
            if dll.TLPMX_findRsrc(c_long(0), byref(count)) >= 0:
                for i in range(count.value):
                    name, model, serial, manuf = (create_string_buffer(1024) for _ in range(4))
                    avail = c_int16(1)
                    dll.TLPMX_getRsrcName(c_long(0), c_uint32(i), name)
                    dll.TLPMX_getRsrcInfo(c_long(0), c_uint32(i), model, serial, manuf, byref(avail))
                    res = name.value.decode("ascii", "replace")
                    pid = _pid_of(res)
                    found.append(dict(resource=res, pid=pid, via="TLPMX", dll=dll, available=bool(avail.value),
                                      model=model.value.decode("ascii", "replace") or PM_PIDS.get(pid, "?"),
                                      serial=serial.value.decode("ascii", "replace")))
        except Exception as e:                               # noqa: BLE001
            log(f"Power meter: TLPMX driver search failed ({e})")
    try:
        import pyvisa
        rm = pyvisa.ResourceManager()
        try:
            names = list(rm.list_resources("USB?*::0x1313::?*::INSTR"))
        finally:
            rm.close()
        for res in names:
            pid = _pid_of(res)
            if pid in PM_PIDS and not any(f["resource"].lower() == res.lower() for f in found):
                serial = res.split("::")[3] if res.count("::") >= 4 else ""
                found.append(dict(resource=res, pid=pid, via="NI-VISA", available=True,
                                  model=PM_PIDS[pid], serial=serial))
    except Exception:                                        # no pyvisa / no NI-VISA: fine if TLPMX found it
        pass
    return found


def _open_visa(resource: str, log: LogFn) -> _VisaLink:
    """Open through NI-VISA with an exclusive lock (the OPM cannot interfere while we hold it)."""
    try:
        import pyvisa
        from pyvisa import constants, errors
    except ImportError as e:
        raise HardwareError("pyvisa is not installed (py -3.12 -m pip install pyvisa)") from e
    try:
        rm = pyvisa.ResourceManager()
    except Exception as e:
        raise HardwareError(f"could not start NI-VISA ({e})") from e
    try:
        res = rm.open_resource(resource, access_mode=constants.AccessModes.exclusive_lock, open_timeout=1000)
    except errors.VisaIOError as e:
        if e.error_code == constants.StatusCode.error_resource_locked:
            rm.close()
            raise HardwareError("the power meter is being used by another program. Close the Thorlabs OPM "
                                "software (and any other copy of this GUI), then connect again.") from None
        if e.error_code == constants.StatusCode.error_resource_not_found:
            rm.close()
            raise HardwareError(f"no instrument at {resource}") from None
        log(f"Power meter: exclusive lock not available ({e}); opening without it, keep OPM closed")
        try:
            res = rm.open_resource(resource)
        except Exception as e2:
            rm.close()
            raise HardwareError(f"could not open {resource} ({e2})") from e2
    except Exception as e:
        rm.close()
        raise HardwareError(f"could not open {resource} ({e})") from e
    return _VisaLink(rm, res, resource)


def _tasklist_text() -> str:
    """Output of Windows' `tasklist` (empty elsewhere or on failure)."""
    import subprocess
    import sys
    if not sys.platform.startswith("win"):
        return ""
    try:
        return subprocess.run(["tasklist", "/FO", "CSV", "/NH"], capture_output=True, text=True, timeout=5,
                              creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0)).stdout
    except Exception:
        return ""


def suspect_processes(text: Optional[str] = None) -> List[str]:
    """Running programs that may be holding a USB instrument: anything Thorlabs / OPM, and other Python
    programs (e.g. an older copy of this GUI that has not finished closing). Windows only."""
    import os
    text = _tasklist_text() if text is None else text
    me = {os.getpid(), os.getppid()}
    hits = []
    for line in text.splitlines():
        parts = [p.strip().strip('"') for p in line.split('","')]
        if len(parts) < 2:
            continue
        name = parts[0]
        try:
            pid = int(parts[1])
        except ValueError:
            continue
        low = name.lower()
        if pid in me:
            continue
        if (any(k in low for k in ("thorlabs", "opm", "powermeter", "pm100", "optical")) or
                low in ("python.exe", "pythonw.exe", "py.exe", "pyw.exe")):
            hits.append(f"{name} (PID {pid})")
    return hits[:8]


def open_meter_link(address: str, log: LogFn):
    """Find and open a Thorlabs power meter; returns a link with write / query / timeout / close."""
    found = find_power_meters(log)
    if found:
        log("Power meter: found " + "; ".join(
            f"{f['model']} {f['serial']} via {f['via']}" + ("" if f["available"] else " (IN USE by another program)")
            for f in found))
    if address:
        pick = next((f for f in found if f["resource"].lower() == address.lower()), None)
        if pick is None:
            log(f"Power meter: {address} not in that list; trying it directly through NI-VISA")
            return _open_visa(address, log)
    else:
        if not found:
            dll_note = ("Thorlabs' TLPMX driver is installed" if _load_tlpmx() is not None else
                        "Thorlabs' TLPMX driver (comes with the OPM software) was not found")
            raise HardwareError(f"no Thorlabs power meter found ({dll_note}). Is it plugged in by USB and "
                                "switched on? Close the OPM software, then connect again.")
        rank = {pid: i for i, pid in enumerate(PM_PREFERENCE)}
        pick = sorted(found, key=lambda f: (not f["available"], rank.get(f["pid"], 99), f["via"] != "TLPMX"))[0]
    if not pick["available"]:
        # often a session that is still closing (this GUI's own previous one, or another program's):
        # look again every PM_IN_USE_RECHECK_S for up to PM_IN_USE_WAIT_S before giving up
        log(f"Power meter: the driver reports the {pick['model']} as in use; waiting up to {PM_IN_USE_WAIT_S:g} s "
            "for it to be free ...")
        t_in_use = time.monotonic()
        while time.monotonic() - t_in_use < PM_IN_USE_WAIT_S:
            time.sleep(PM_IN_USE_RECHECK_S)
            again = next((f for f in find_power_meters(lambda m: None)
                          if f["resource"].lower() == pick["resource"].lower()), None)
            if again is not None and again["available"]:
                pick = again
                log(f"Power meter: free after {time.monotonic() - t_in_use:.0f} s")
                break
    if not pick["available"]:
        procs = suspect_processes()
        raise HardwareError(
            f"the {pick['model']} is being used by another program. "
            + (f"Running now: {', '.join(procs)}. End the one that holds it in Task Manager (an older copy of this "
               "GUI shows up as python / pythonw), close the Thorlabs OPM, then connect again." if procs else
               "Close the Thorlabs OPM (check the system tray) and any other copy of this GUI. If nothing else "
               "is open, unplug the meter's USB cable for 10 s, plug it back in and connect again."))
    log(f"Power meter: opening {pick['resource']} via {pick['via']}")
    if pick["via"] == "TLPMX":
        return _TlpmxLink(pick["dll"], pick["resource"])
    return _open_visa(pick["resource"], log)


class ThorlabsPowerMeter(PowerMeter):
    """Thorlabs PM100D2 / PM100D3 (and the older PM100D) over SCPI.

    The meter is reached through Thorlabs' TLPMX driver or NI-VISA (see open_meter_link); both
    carry the same SCPI commands. Close the Thorlabs OPM software first: it holds the meter.
    On connect every setting that changes the reading is set explicitly (power mode, unit W,
    auto-range, wavelength, averaging), each one is checked against the meter's error queue,
    and the settings before / after are logged so a difference with the OPM can be traced.
    PM100D2 differences handled here: wavelength must be a whole number of nm, one averaging
    count is 1 ms (old PM100D ~3 ms), sensor ID fields are quoted, and after a READ? timeout
    nothing may be sent for 10 s (its manual warns the interface crashes otherwise)."""

    def __init__(self, resource: str = PM_ADDRESS):
        self.resource = resource
        self._inst = None
        self._lock = threading.RLock()
        self.state: dict = {}
        self.model = ""
        self._quiet = False              # PM100D2/D3: pause after a timeout before sending anything else
        self._quiet_until = 0.0          # time.monotonic() before which nothing is sent
        self._key = ""                   # "<model> <firmware>": which entry of pm_unsupported.json applies
        self._miss: Dict[str, int] = {}  # settings query -> connects in a row it got no answer (pm_unsupported.json)
        self._missed_now: set = set()    # ... counted once per connect
        self._misses = 0                 # setting queries in a row that got no answer (this pass)
        self.notes: List[str] = []       # things worth logging that the meter reported (e.g. harmless errors)

    @property
    def new_generation(self) -> bool:
        return "PM100D2" in self.model or "PM100D3" in self.model

    # -- low-level helpers (call with self._lock held) ---------------------
    def _responsivity(self) -> Optional[float]:
        """Photodiode responsivity in A/W, or None if this meter cannot report it (old PM100D firmware
        2.6.0 does not know the query)."""
        v = self._opt_qf("SENS:CORR:POW:PDIO:RESP?")
        return v if v is not None and v > 0 else None

    def _gate(self) -> None:
        """PM100D2/D3: after a timeout send nothing for a while (its manual: after a READ? timeout wait
        10 s, or the remote interface can lock up)."""
        wait = self._quiet_until - time.monotonic()
        if wait > 0:
            time.sleep(wait)

    def _q(self, cmd: str) -> str:
        self._gate()
        try:
            return self._inst.query(cmd).strip()
        except Exception as e:
            if _is_timeout(e) and self._quiet:
                self._quiet_until = time.monotonic() + PM_TIMEOUT_RECOVERY_S
            raise

    # -- setting queries the meter may not know ------------------------------
    def _load_skip(self) -> None:
        try:
            got = json.loads(PM_UNSUPPORTED_FILE.read_text()).get(self._key, {})
            self._miss = {str(k): int(v) for k, v in got.items()} if isinstance(got, dict) else {}
        except Exception:                                  # noqa: BLE001 - no file yet / unreadable
            self._miss = {}
        self._missed_now = set()

    def _save_skip(self) -> None:
        try:
            data = json.loads(PM_UNSUPPORTED_FILE.read_text()) if PM_UNSUPPORTED_FILE.exists() else {}
        except Exception:                                  # noqa: BLE001
            data = {}
        data[self._key] = dict(sorted(self._miss.items()))
        try:
            PM_UNSUPPORTED_FILE.write_text(json.dumps(data, indent=2))
        except OSError:
            pass

    def skipped_queries(self) -> List[str]:
        return sorted(k for k, n in self._miss.items() if n >= PM_SKIP_AFTER_MISSES)

    def _opt_q(self, cmd: str) -> Optional[str]:
        """A settings query that this meter may not support. A query the meter does not know gets no
        answer at all, so: short timeout (PM_QUERY_TIMEOUT_MS) and a short pause after a miss
        (PM_QUERY_QUIET_S) instead of 5 s + 10 s. A query unanswered on PM_SKIP_AFTER_MISSES connects in
        a row is not asked any more (pm_unsupported.json; an answer resets its count). After 3 misses in
        a row the rest of this pass is skipped (the meter may have stopped answering altogether)."""
        if self._miss.get(cmd, 0) >= PM_SKIP_AFTER_MISSES or self._misses >= 3 or cmd in self._missed_now:
            return None
        old = self._inst.timeout
        self._gate()
        try:
            self._inst.timeout = PM_QUERY_TIMEOUT_MS
            text = self._inst.query(cmd).strip()
            self._misses = 0
            if self._miss.pop(cmd, None) is not None:
                self._save_skip()
            return text.strip('"')
        except Exception as e:                             # noqa: BLE001
            if not _is_timeout(e):
                return None
            self._misses += 1
            self._quiet_until = time.monotonic() + PM_QUERY_QUIET_S
            if cmd not in self._missed_now:
                self._missed_now.add(cmd)
                self._miss[cmd] = self._miss.get(cmd, 0) + 1
                self._save_skip()
            if self._miss[cmd] >= PM_SKIP_AFTER_MISSES:
                self.notes.append(f"no answer to '{cmd}' again: this meter does not seem to know it, so it is not "
                                  f"asked any more (listed in {PM_UNSUPPORTED_FILE.name})")
            else:
                self.notes.append(f"no answer to '{cmd}' within {PM_QUERY_TIMEOUT_MS / 1000:g} s (skipped from now "
                                  "on if that happens on the next connect too)")
            if self._misses >= 3:
                self.notes.append("3 settings queries in a row got no answer: skipping the rest of them this time")
            return None
        finally:
            try:
                self._inst.timeout = old
            except Exception:                              # noqa: BLE001
                pass

    def _opt_qf(self, cmd: str) -> Optional[float]:
        t = self._opt_q(cmd)
        try:
            return None if t is None else float(t)
        except ValueError:
            return None

    def _w(self, cmd: str) -> None:
        self._gate()
        self._inst.write(cmd)

    def _qf(self, cmd: str) -> Optional[float]:
        try:
            return float(self._q(cmd).strip('"'))
        except Exception:
            return None

    def _errors(self) -> list:
        """Drain the meter's error queue; returns the errors as strings."""
        out = []
        for _ in range(20):
            try:
                e = self._q("SYST:ERR?")
            except Exception:
                break
            if not e or e.startswith("0") or e.startswith("+0"):
                break
            out.append(e)
        return out

    @staticmethod
    def _err_code(e: str) -> Optional[int]:
        try:
            return int(e.split(",")[0].strip().strip('"'))
        except ValueError:
            return None

    def _set(self, cmd: str, what: str) -> None:
        self._w(cmd)
        errs = self._errors()
        bad = [e for e in errs if self._err_code(e) not in PM_HARMLESS_ERRORS]
        for e in errs:
            if e not in bad:
                self.notes.append(f"the meter answered {what} ({cmd}) with {e}: a measurement was already running; "
                                  "the setting itself is applied (harmless)")
        if bad:
            raise HardwareError(f"the power meter rejected {what} ({cmd}): {bad[0]}")

    def _flush_notes(self, log: LogFn) -> None:
        for n in self.notes:
            log(f"Power meter: NOTE {n}")
        self.notes.clear()

    # -- public ------------------------------------------------------------
    def _identify(self, log: LogFn) -> str:
        """*IDN?, asked at most twice (with the quiet time between). A meter that does not answer is
        not configured further: a burst of commands into a stuck PM100D2 keeps it stuck."""
        for attempt in (1, 2):
            try:
                idn = self._q("*IDN?")
                if idn:
                    return idn
            except Exception as e:                           # noqa: BLE001
                if attempt == 1:
                    log(f"Power meter: no answer to *IDN? ({e}); "
                        + (f"waiting {PM_TIMEOUT_RECOVERY_S:g} s (the PM100D2 must not be sent anything right "
                           "after a timeout) and asking once more" if self._quiet else "asking once more"))
                    if not self._quiet:
                        time.sleep(1.0)
        raise HardwareError("the power meter is connected but does not answer. Its USB interface has probably "
                            "locked up: unplug the meter's USB cable (or switch it off), wait 10 s, plug it back "
                            "in, wait until its screen is up, then Connect. (Close the Thorlabs OPM if it is open.)")

    def open(self, log: LogFn, wavelength_nm: float, averaging: int) -> None:
        t0 = time.monotonic()
        self._inst = open_meter_link(self.resource, log)
        self._quiet = _pid_of(getattr(self._inst, "resource", "")) == 0x8099
        self._quiet_until = 0.0
        self.notes = []
        try:
            self._inst.timeout = 5000
            time.sleep(PM_INIT_SETTLE_S)                     # Thorlabs' examples wait 1 s before the first command
            with self._lock:
                idn = self._identify(log)
                parts = [p.strip() for p in idn.split(",")]
                self.model = parts[1] if len(parts) > 1 else idn
                self._key = " ".join(parts[1:2] + parts[3:4]) or idn      # model + firmware
                self._quiet = self._quiet or self.new_generation
                log(f"Power meter: {idn} (via {self._inst.via})")
                self._load_skip()
                if self.skipped_queries():
                    log(f"Power meter: not asking {', '.join(self.skipped_queries())} (this meter did not answer them "
                        f"before; delete {PM_UNSUPPORTED_FILE.name} to try them again)")
                old_errs = self._errors()                        # left over from earlier sessions
                if old_errs:
                    log(f"Power meter: cleared old errors: {'; '.join(old_errs)}")
                # stop a measurement that may still be running (e.g. from a session that ended while reading);
                # otherwise the PM100D2 answers the next setting with -213 "Init ignored"
                self._w("ABOR")
                self._errors()
                before = self._query_state()
                self._flush_notes(log)
                log(f"Power meter: found it set to  {describe_meter_state(before)}")
                self._set("CONF:POW", "power measurement mode")
                conf = self._opt_q("CONF?")
                if conf is not None and not conf.upper().startswith("POW"):
                    raise HardwareError(f"the power meter is still in '{conf}' mode after CONF:POW (it should "
                                        "measure optical power). Close the OPM, unplug the meter for 10 s and try again")
                self._set("SENS:POW:UNIT W", "unit W")
                self._set("SENS:POW:RANG:AUTO ON", "auto-range")
                self.set_wavelength_nm(wavelength_nm)
                self.set_averaging(averaging)
                after = self._query_state()
                self.state = after
                self._flush_notes(log)
            log(f"Power meter: now set to  {describe_meter_state(after)}  (connected in {time.monotonic() - t0:.0f} s)")
            for note in self._compare(before, after):
                log(f"Power meter: NOTE {note}")
        except HardwareError:
            self._flush_notes(log)
            self.close()
            raise
        except Exception as e:
            self._flush_notes(log)
            self.close()
            raise HardwareError(f"could not set up the power meter ({e}). Is the Thorlabs OPM software closed?") from e

    @staticmethod
    def _compare(before: dict, after: dict) -> list:
        """Explain settings that make this GUI read differently from what the OPM showed."""
        notes = []
        wb, wa = before.get("wavelength_nm"), after.get("wavelength_nm")
        rb, ra = before.get("responsivity_a_w"), after.get("responsivity_a_w")
        if wb is not None and wa is not None and abs(wb - wa) > 0.5:
            msg = f"the meter was set to {wb:g} nm (probably by the OPM); it is now {wa:g} nm."
            if rb and ra:
                msg += (f" Responsivity {rb:.3f} -> {ra:.3f} A/W, so the same light now reads "
                        f"{rb / ra:.2f}x what the OPM showed. Use the wavelength the laser is really at.")
            notes.append(msg)
        att = after.get("attenuation_db")
        if att:
            notes.append(f"a user attenuation of {att:g} dB is set in the meter: every reading is scaled by "
                         f"{10 ** (att / 10):.3g}x (this also applies in the OPM).")
        if before.get("unit") and str(before["unit"]).upper() != "W":
            notes.append(f"the meter's unit was {before['unit']}; it has been set to W.")
        if before.get("config") and not str(before["config"]).upper().startswith("POW"):
            what = "photocurrent (A)" if str(before["config"]).upper().startswith("CURR") else f"'{before['config']}'"
            notes.append(f"the meter was measuring {what}, which the OPM leaves it in; it has been switched to "
                         "optical power (W). Without this the readings would be the photocurrent shown as watts.")
        if before.get("auto_range") is False:
            notes.append(f"the meter was on a manual range (<= {before.get('range_w')} W); auto-range is now on.")
        return notes

    def _query_state(self) -> dict:
        """Read the settings that change the reading (call with the lock held). Every query here is
        optional: one the meter does not answer is remembered and skipped from then on (_opt_q)."""
        self._misses = 0
        sensor = None
        sid_text = self._opt_q("SYST:SENS:IDN?")
        if sid_text:
            sid = [f.strip().strip('"') for f in sid_text.split(",")]
            sensor = f"{sid[0]} (S/N {sid[1]})" if len(sid) > 1 else sid[0]
        auto = self._opt_qf("SENS:POW:RANG:AUTO?")
        avg = self._opt_qf("SENS:AVER:COUN?")
        st = dict(
            sensor=sensor,
            wavelength_nm=self._opt_qf("SENS:CORR:WAV?"),
            auto_range=None if auto is None else bool(auto),
            averaging=None if avg is None else int(avg),
            avg_ms_per_count=1.0 if self.new_generation else 3.0,
            config=self._opt_q("CONF?"),
            unit=self._opt_q("SENS:POW:UNIT?"),
            responsivity_a_w=self._responsivity(),
            attenuation_db=self._opt_qf("SENS:CORR:LOSS:INP:MAGN?"),
            range_w=self._opt_qf("SENS:POW:RANG:UPP?"),
        )
        self._errors()                    # a sensor without e.g. responsivity may raise errors; ignore them
        return st

    def read_state(self) -> dict:
        with self._lock:
            if self._inst is None:
                raise HardwareError("power meter is not connected")
            self.state = self._query_state()
            return dict(self.state)

    def take_notes(self) -> List[str]:
        """Notes collected since the last call (e.g. queries the meter did not answer)."""
        with self._lock:
            out, self.notes = list(self.notes), []
            return out

    def close(self) -> None:
        with self._lock:
            if self._inst is not None:
                try:
                    self._inst.close()
                except Exception:
                    pass
            self._inst = None

    def set_wavelength_nm(self, nm: float) -> None:
        nm = float(nm)
        if self.new_generation and abs(nm - round(nm)) > 1e-9:
            nm = float(round(nm))                       # the PM100D2 only takes whole nanometres
        with self._lock:
            arg = f"{int(round(nm))}" if abs(nm - round(nm)) < 1e-9 else f"{nm:g}"
            self._set(f"SENS:CORR:WAV {arg}", f"wavelength {arg} nm")
            got = self._opt_qf("SENS:CORR:WAV?")
            if got is not None and abs(got - nm) > 0.5:
                lo, hi = self._opt_qf("SENS:CORR:WAV? MIN"), self._opt_qf("SENS:CORR:WAV? MAX")
                raise HardwareError(f"the power meter stayed at {got:g} nm instead of {nm:g} nm "
                                    f"(this sensor covers {lo:g}-{hi:g} nm)" if lo and hi else
                                    f"the power meter stayed at {got:g} nm instead of {nm:g} nm")
            self.state = {**self.state, "wavelength_nm": got, "responsivity_a_w": self._responsivity()}
            self._errors()

    def set_averaging(self, n: int) -> None:
        with self._lock:
            self._set(f"SENS:AVER:COUN {int(n)}", f"averaging {int(n)}")
            self.state = {**self.state, "averaging": int(n)}

    def read_w(self) -> float:
        with self._lock:
            if self._inst is None:
                raise HardwareError("power meter is not connected")
            self._gate()
            try:
                text = self._inst.query("READ?").strip()
            except Exception as e:
                if _is_timeout(e):
                    # the PM100D2 manual: after a READ? timeout send nothing for 10 s, or the
                    # remote interface crashes. Keep the lock so no other thread sends either.
                    self._quiet_until = time.monotonic() + PM_TIMEOUT_RECOVERY_S
                    time.sleep(PM_TIMEOUT_RECOVERY_S)
                raise HardwareError(f"power meter read failed ({e})") from e
        try:
            w = float(text)
        except ValueError:
            raise HardwareError(f"power meter sent an unreadable value '{text[:40]}'") from None
        if not math.isfinite(w) or abs(w) > 1e30:
            raise HardwareError("power meter reports an invalid reading (out of range or no sensor)")
        return w


PM100D = ThorlabsPowerMeter          # old name, kept for scripts that import it


class SimPowerMeter(PowerMeter):
    """Reads the simulated coupling peak (see SimWorld)."""

    def __init__(self):
        self.state = {}
        self._avg = PM_AVERAGING
        self._lock = threading.Lock()
        self._open = False

    def open(self, log: LogFn, wavelength_nm: float, averaging: int) -> None:
        self._open, self._avg = True, averaging
        self.state = dict(sensor="S144C (SIMULATED)", config="POW", unit="W", wavelength_nm=float(wavelength_nm),
                          responsivity_a_w=1.0, attenuation_db=0.0, auto_range=True, range_w=None,
                          averaging=int(averaging), avg_ms_per_count=1.0)
        log("Power meter (SIMULATED): PM100D2")
        log(f"Power meter: now set to  {self.summary()}")

    def close(self) -> None:
        self._open = False

    def set_wavelength_nm(self, nm: float) -> None:
        self.state = {**self.state, "wavelength_nm": float(nm)}

    def set_averaging(self, n: int) -> None:
        self._avg = n
        self.state = {**self.state, "averaging": int(n)}

    def read_w(self) -> float:
        if not self._open:
            raise HardwareError("power meter is not connected")
        with self._lock:
            time.sleep(0.003 * min(self._avg, 50) * SIM_TIME_SCALE)    # averaging takes time
            return sim_world.power_w()


def make_power_meter(sim: bool) -> PowerMeter:
    return SimPowerMeter() if sim else ThorlabsPowerMeter()


class PowerMonitor:
    """Polls the meter on a background thread and publishes every reading.
    `read_now()` gives the optimizer a fresh reading through the same (locked) meter."""

    def __init__(self, meter: PowerMeter, on_reading: Callable[[float, float], None],
                 on_error: Callable[[Exception], None], period_s: float = 0.08):
        self.meter, self.on_reading, self.on_error, self.period_s = meter, on_reading, on_error, period_s
        self._stop = threading.Event()
        self._paused = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def pause(self) -> None:
        """Stop background polling (e.g. while the optimizer reads the meter itself)."""
        self._paused.set()

    def resume(self) -> None:
        self._paused.clear()

    def start(self) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(3.0)
        self._thread = None

    def read_now(self) -> float:
        w = self.meter.read_w()
        self.on_reading(time.time(), w)
        return w

    def _run(self) -> None:
        errors = 0
        while not self._stop.is_set():
            if self._paused.is_set():
                self._stop.wait(self.period_s)
                continue
            try:
                self.on_reading(time.time(), self.meter.read_w())
                errors = 0
            except Exception as e:                       # noqa: BLE001
                errors += 1
                if errors >= 5:
                    self.on_error(e)
                    return
            self._stop.wait(self.period_s)


# ------------------------------------------------------------------- laser --
@dataclass
class ScanResult:
    wavelength_nm: "object"          # numpy arrays (kept untyped so numpy stays a lazy import)
    ch1_v: "object"
    ch2_v: "object"                  # may be None if the recorder had no second channel
    headers: tuple = CSV_COLUMNS     # column names as the laser reports them, e.g. "Fine In 1 (V)"

    @property
    def n(self) -> int:
        return len(self.wavelength_nm)

    def keeping(self, detectors) -> "ScanResult":
        """The same scan with only these detectors (1 and / or 2); the others set to None, so what is shown
        afterwards (Detectors tab, viewer) matches what was saved."""
        keep = set(detectors)
        return ScanResult(self.wavelength_nm, self.ch1_v if 1 in keep else None,
                          self.ch2_v if 2 in keep else None, self.headers)


SAVE_DETECTORS = {"both": (1, 2), "1": (1,), "2": (2,)}   # Laser scan tab "Save" choice -> detectors in the file


def detector_label(k: int, names: Optional[dict] = None) -> str:
    port = next(p for n, p, _a, _c in DETECTOR_INPUTS if n == k)
    name = (names or {}).get(k, "").strip()
    return f"detector {k} ({port}{', ' + name if name else ''})"


def detector_report(res: ScanResult, names: Optional[dict] = None) -> List[str]:
    """One line per detector: the range it recorded during the scan, with a WARNING if it was not
    recorded, sits on another input than expected, stays flat (dark / unplugged) or looks clipped."""
    import numpy as np
    out = []
    data = {1: res.ch1_v, 2: res.ch2_v}
    for k, port, _attr, _code in DETECTOR_INPUTS:
        label = detector_label(k, names)
        v = data.get(k)
        if v is None or len(v) == 0:
            out.append(f"WARNING {label} was NOT recorded: the laser's recorder has no channel {k}. Set the Wide "
                       f"Scan's recorder channel {k} to {port} in TOPAS, or reconnect the laser and scan again")
            continue
        header = res.headers[k] if len(res.headers) > k else ""
        v = np.asarray(v)
        lo, hi, mean = float(v.min()), float(v.max()), float(v.mean())
        line = f"{label}: {lo:.4g} to {hi:.4g} V (mean {mean:.4g} V)"
        if header and port.lower() not in header.lower():
            line += f" - WARNING: this column is '{header}', not {port}"
        if hi - lo < DETECTOR_FLAT_V:
            line += (f" - WARNING: almost flat (changes < {DETECTOR_FLAT_V * 1000:g} mV): no light on it, detector "
                     "off or unplugged, or its gain too low")
        else:
            top = int(np.count_nonzero(v >= hi))
            # clipped = samples PILE UP at the maximum: many more exactly there than in the 1 % just below it
            # (a smooth or quantised top has about as many just below)
            near = int(np.count_nonzero((v >= hi - 0.01 * (hi - lo)) & (v < hi)))
            if top > DETECTOR_CLIP_FRAC * v.size and top > 3 * near and hi > 0.2:
                line += (f" - WARNING: {top / v.size:.1%} of the samples sit exactly at the maximum: the signal looks "
                         "CLIPPED (lower the detector's gain or the light on it)")
        out.append(line)
    return out


def check_triangle(res: ScanResult, log: LogFn) -> bool:
    """After a triangle scan: does the recorded wavelength go up to the far end and come back? (endpoint check,
    from the grad student's ln_hardware_both_scans.py). Only logs; the data is kept either way."""
    import numpy as np
    x = np.asarray(res.wavelength_nm, dtype=np.float64)
    if x.size < 3 or not np.all(np.isfinite(x)):
        log("Laser: WARNING cannot verify the triangle's wavelength trajectory")
        return False
    span = float(np.ptp(x))
    turn = int(np.argmax(np.abs(x - x[0])))         # the turning point: the sample farthest from the start
    legs = min(abs(float(x[turn] - x[0])), abs(float(x[turn] - x[-1])))
    if span <= 0 or not 0 < turn < x.size - 1 or legs < 0.8 * span:
        log("Laser: WARNING the recording does not look like two full scan legs (forward and back); "
            "raw data kept")
        return False
    log(f"Laser: triangle recorded, forward {turn + 1:,} samples and back {x.size - turn - 1:,} samples "
        f"(turning at {float(x[turn]):.3f} nm)")
    return True


def triangle_turn(wl) -> int:
    """Index of the turning point of a triangle scan (the sample farthest from the first one), or -1 if the
    wavelengths only go one way (a sawtooth)."""
    import numpy as np
    x = np.asarray(wl, dtype=np.float64)
    if x.size < 3:
        return -1
    i = int(np.argmax(np.abs(x - x[0])))
    return i if 0 < i < x.size - 1 and abs(float(x[-1] - x[i])) > 0.5 * abs(float(x[i] - x[0])) else -1


class Scanner:
    detector_names: Dict[int, str]
    last_result: Optional[ScanResult] = None

    def open(self, log: LogFn) -> None: ...
    def close(self) -> None: ...

    def scan(self, begin_nm: float, end_nm: float, speed_nm_s: float,
             progress: ProgressFn, log: LogFn, abort: threading.Event, triangular: bool = False) -> ScanResult:
        """One Wide Scan and its download (sweep + fetch). triangular: see sweep()."""
        self.sweep(begin_nm, end_nm, speed_nm_s, progress, log, abort, triangular)
        return self.fetch(progress, log, abort)

    def sweep(self, begin_nm: float, end_nm: float, speed_nm_s: float,
              progress: ProgressFn, log: LogFn, abort: threading.Event, triangular: bool = False) -> None:
        """Run the Wide Scan only; the samples stay in the laser's recorder until fetch(). The stage may move
        once this returns (the Row optimizes the next sample while the previous one is fetched and saved),
        but no other sweep may start before fetch() has read them.
        triangular=False: sawtooth, begin -> end once. True: triangle, begin -> end -> begin (both legs are
        recorded, in that order, so the file has ~2x the samples and takes ~2x as long)."""
        raise HardwareError("the laser is not connected")

    def fetch(self, progress: ProgressFn, log: LogFn, abort: threading.Event) -> ScanResult:
        """Download the samples of the last sweep() from the laser's recorder."""
        raise HardwareError("the laser is not connected")

    def read_detectors(self) -> Optional[tuple]:
        """Live voltages of the detector inputs (V), or None while a scan has the laser."""
        return None

    def read_detector_v(self, k: int, timeout_s: float = 5.0) -> float:
        """One fresh reading of detector k's input (V), waiting up to timeout_s for the connection (the live
        readout borrows it every 0.5 s). Raises HardwareError if it cannot be read."""
        raise HardwareError("the laser is not connected, so the detectors cannot be read")

    def _finish(self, res: ScanResult, log: LogFn) -> ScanResult:
        self.last_result = res
        for line in detector_report(res, getattr(self, "detector_names", {})):
            log("Laser: " + line)
        return res


class TopticaScanner(Scanner):
    """DLC pro / CTL Wide Scan through toptica-lasersdk."""

    def __init__(self):
        self._dlc = None
        self._lock = threading.Lock()          # one user of the laser connection at a time (scan vs live readout)
        self._swept = False                    # a sweep's samples are waiting in the recorder
        self._triangular = False               # shape of that sweep
        self.detector_names = {}
        self.last_result = None

    def open(self, log: LogFn) -> None:
        try:
            from toptica.lasersdk.dlcpro.v3_3_3 import DLCpro, NetworkConnection
        except ImportError as e:
            raise HardwareError("toptica-lasersdk is not installed (py -3.12 -m pip install toptica-lasersdk)") from e
        try:
            dlc = DLCpro(NetworkConnection(LASER_HOST, LASER_COMMAND_PORT, LASER_MONITOR_PORT))
            dlc.open()
        except Exception as e:
            raise HardwareError(f"could not reach the DLC pro at {LASER_HOST}:{LASER_COMMAND_PORT} ({e})") from e
        self._dlc = dlc
        try:
            laser = dlc.laser1
            log(f"Laser: {dlc.system_model.get()}, S/N {dlc.serial_number.get()}, firmware {dlc.fw_ver.get()}")
            log(f"Laser: CC {'on' if laser.dl.cc.enabled.get() else 'off'} ({laser.dl.cc.current_act.get():.1f} mA), "
                f"PC {'on' if laser.dl.pc.enabled.get() else 'off'} ({laser.dl.pc.voltage_act.get():.1f} V), "
                f"wavelength {laser.ctl.wavelength_act.get():.3f} nm")
        except Exception as e:      # status read-out is informational only
            log(f"Laser connected, but the status read-out failed: {e}")
        try:
            inputs = dlc.laser1.recorder.inputs
            chans = []
            for k, port, attr, code in DETECTOR_INPUTS:
                sig = int(getattr(inputs, f"channel{k}").signal.get())
                v = getattr(dlc.io, attr).value_act.get()
                chans.append(f"recorder channel {k} = {DLC_SIGNAL_NAMES.get(sig, f'signal {sig}')}"
                             + ("" if sig == code else f" (will be set to {port} for detector {k} before each scan)")
                             + f"; {port} now {v:.4g} V")
            log("Laser: " + "; ".join(chans))
        except Exception as e:      # noqa: BLE001 - informational
            log(f"Laser: could not read the detector inputs / recorder channels ({e})")

    def close(self) -> None:
        if self._dlc is not None:
            got = self._lock.acquire(timeout=3.0)
            try:
                self._dlc.close()
            finally:
                self._dlc = None
                if got:
                    self._lock.release()

    def read_detectors(self) -> Optional[tuple]:
        if self._dlc is None or not self._lock.acquire(blocking=False):
            return None                            # a scan is using the connection
        try:
            io = self._dlc.io
            return tuple(float(getattr(io, attr).value_act.get()) for _k, _p, attr, _c in DETECTOR_INPUTS)
        finally:
            self._lock.release()

    def read_detector_v(self, k: int, timeout_s: float = 5.0) -> float:
        attr = {kk: a for kk, _p, a, _c in DETECTOR_INPUTS}.get(k)
        if attr is None:
            raise HardwareError(f"there is no detector {k}")
        if self._dlc is None:
            raise HardwareError("the laser is not connected, so the detectors cannot be read")
        if not self._lock.acquire(timeout=timeout_s):
            raise HardwareError(f"could not read detector {k}: the laser connection stayed busy for {timeout_s:g} s")
        try:
            return float(getattr(self._dlc.io, attr).value_act.get())
        except Exception as e:                     # noqa: BLE001
            raise HardwareError(f"could not read detector {k} ({e})") from e
        finally:
            self._lock.release()

    def _set_recorder_inputs(self, rec, log: LogFn) -> None:
        """Recorder channel k must record detector k's input (so column k+1 of the file is detector k)."""
        for k, port, _attr, code in DETECTOR_INPUTS:
            ch = getattr(rec.inputs, f"channel{k}")
            try:
                sig = int(ch.signal.get())
                if sig != code:
                    ch.signal.set(code)
                    log(f"Laser: recorder channel {k} was {DLC_SIGNAL_NAMES.get(sig, f'signal {sig}')}; now {port} "
                        f"(detector {k})")
            except Exception as e:                 # noqa: BLE001 - the scan still runs; the report says what came out
                log(f"Laser: WARNING could not set recorder channel {k} to {port} ({e})")

    def scan(self, begin_nm, end_nm, speed_nm_s, progress, log, abort, triangular=False) -> ScanResult:
        with self._lock:                         # nothing else uses the laser between the sweep and the download
            self._sweep(begin_nm, end_nm, speed_nm_s, progress, log, abort, triangular)
            return self._fetch(progress, log, abort)

    def sweep(self, begin_nm, end_nm, speed_nm_s, progress, log, abort, triangular=False) -> None:
        with self._lock:
            self._sweep(begin_nm, end_nm, speed_nm_s, progress, log, abort, triangular)

    def fetch(self, progress, log, abort) -> ScanResult:
        with self._lock:
            return self._fetch(progress, log, abort)

    def _fetch(self, progress, log, abort) -> ScanResult:
        if self._dlc is None:
            raise HardwareError("the laser is not connected")
        if not self._swept:
            raise HardwareError("no recorded scan to download (sweep first)")
        laser = self._dlc.laser1
        res = self._download_recording(laser.recorder, laser.wide_scan, progress, log, abort)
        self._swept = False
        if self._triangular:
            check_triangle(res, log)
        return self._finish(res, log)

    def _sweep(self, begin_nm, end_nm, speed_nm_s, progress, log, abort, triangular=False) -> None:
        if self._dlc is None:
            raise HardwareError("the laser is not connected")
        self._swept = False
        self._triangular = bool(triangular)
        laser = self._dlc.laser1
        ws, rec = laser.wide_scan, laser.recorder

        smin, smax = ws.speed_min.get(), ws.speed_max.get()
        if not smin <= speed_nm_s <= smax:
            raise HardwareError(f"scan speed {speed_nm_s:g} nm/s is outside the laser's range {smin:g}-{smax:g} nm/s")

        # the roadmap's scan needs the current and piezo drivers on
        for label, drv in (("current (CC)", laser.dl.cc), ("piezo (PC)", laser.dl.pc)):
            if not drv.enabled.get():
                log(f"Laser: switching {label} driver on")
                drv.enabled.set(True)

        ws.stop()                                  # make sure no earlier scan is running
        time.sleep(0.3)
        idle_state = ws.state_txt.get()
        ws.scan_begin.set(float(begin_nm))
        ws.scan_end.set(float(end_nm))
        ws.speed.set(float(speed_nm_s))
        ws.continuous_mode.set(False)              # one sweep, not endless repeat
        # ALWAYS set the shape: the laser keeps the last one (from TOPAS or an earlier triangle scan), so a
        # "sawtooth" scan would otherwise come back as a triangle with twice the samples
        shape = WIDE_SCAN_TRIANGLE if triangular else WIDE_SCAN_SAWTOOTH
        try:
            ws.shape.set(shape)
            got = int(ws.shape.get())
        except Exception as e:                     # noqa: BLE001
            raise HardwareError(f"could not set the Wide Scan shape ({e})") from e
        if got != shape:
            raise HardwareError(f"the laser did not accept the scan shape (asked {shape}, it reports {got})")
        self._set_recorder_inputs(rec, log)        # detector 1 -> channel 1, detector 2 -> channel 2
        duration = abs(end_nm - begin_nm) / speed_nm_s * (2 if triangular else 1)
        if triangular:
            log(f"Laser: Triangle Wide Scan {begin_nm:g} -> {end_nm:g} -> {begin_nm:g} nm at {speed_nm_s:g} nm/s "
                f"(~{duration:.0f} s)")
        else:
            log(f"Laser: Wide Scan {begin_nm:g} -> {end_nm:g} nm at {speed_nm_s:g} nm/s (~{duration:.0f} s)")

        ws.start()
        t0 = time.monotonic()
        deadline = t0 + 2 * duration + 30
        left_idle = False
        last_log = 0.0
        try:
            while True:
                if abort.is_set():
                    raise Aborted("scan stopped")
                state = ws.state_txt.get()
                running = state != idle_state
                left_idle = left_idle or running
                prog = ws.progress.get()
                progress(min(prog, 100) / 100.0 * 0.8, f"Scanning... {prog}%  ({ws.remaining_time.get()} s left)")
                if time.monotonic() - last_log > 2.0:
                    last_log = time.monotonic()
                    log(f"Laser: state '{state}', progress {prog}%")
                if left_idle and not running:
                    break
                if not left_idle and time.monotonic() - t0 > 5.0:
                    raise HardwareError(f"the Wide Scan never started (state stayed '{state}')")
                if time.monotonic() > deadline:
                    raise HardwareError("the scan did not finish in time")
                time.sleep(0.25)
        except BaseException:
            try:
                ws.stop()
            except Exception:
                pass
            raise

        time.sleep(0.5)                            # let the recorder finish
        self._swept = True

    @staticmethod
    def _channel_header(ch, fallback: str) -> str:
        try:
            name, unit = ch.name.get().strip(), ch.unit.get().strip()
        except Exception:
            return fallback
        if not name:
            return fallback
        return f"{name} ({unit})" if unit else name

    def _download_recording(self, rec, ws, progress: ProgressFn, log: LogFn, abort: threading.Event) -> ScanResult:
        """Every recorded sample, as TOPAS's "Export data" saves them (not the reduced graph view)."""
        import numpy as np
        from array import array
        from toptica.lasersdk.utils.dlcpro import extract_float_arrays

        total = int(rec.data.recorded_sample_count.get() or ws.recorder_sample_count.get() or 0)
        if total <= 0:
            raise HardwareError("the scan finished but the recorder holds no samples")
        log(f"Laser: scan done, downloading {total:,} recorded samples")
        xs, ys, Ys = array("f"), array("f"), array("f")
        idx, t0 = 0, time.monotonic()
        chunk = RECORDER_CHUNK_TRY
        while idx < total:
            if abort.is_set():
                raise Aborted("download stopped")
            try:
                data = rec.data.get_data(idx, chunk)
            except Exception as e:                     # larger requests not accepted: use the safe size
                if chunk == RECORDER_CHUNK:
                    raise HardwareError(f"reading the recorded data failed at sample {idx:,} ({e})") from e
                log(f"Laser: {chunk}-sample requests not accepted ({e}); using {RECORDER_CHUNK}")
                chunk = RECORDER_CHUNK
                continue
            blocks = extract_float_arrays("xyY", data)
            got = min(len(blocks.get("x", ())), len(blocks.get("y", ())))
            if got == 0:
                break
            xs.extend(blocks["x"][:got]); ys.extend(blocks["y"][:got])
            if "Y" in blocks and len(Ys) == idx:
                Ys.extend(blocks["Y"][:got])
            idx += got
            progress(0.8 + 0.12 * min(idx / total, 1.0), f"Downloading data... {idx:,} / {total:,}")
        if idx < total:
            log(f"Laser: WARNING, only {idx:,} of {total:,} samples could be read")
        log(f"Laser: downloaded {idx:,} samples in {time.monotonic() - t0:.1f} s")
        headers = (self._channel_header(rec.data.channelx, CSV_COLUMNS[0]),
                   self._channel_header(rec.data.channel1, CSV_COLUMNS[1]),
                   self._channel_header(rec.data.channel2, CSV_COLUMNS[2]))
        has_Y = len(Ys) == len(xs) and len(xs) > 0
        return ScanResult(np.frombuffer(xs, dtype=np.float32), np.frombuffer(ys, dtype=np.float32),
                          np.frombuffer(Ys, dtype=np.float32) if has_Y else None,
                          headers if has_Y else headers[:2])


def simulated_transmission(wl_nm):
    """Fake ring transmission for --sim (V): a grating-coupler envelope with ring resonances every
    1.6 nm (one at 1529.95 nm, inside batch_fit_Q's default 1529.4-1530.5 nm window), loaded Q
    2.5-3.5e5 and 40-80 % deep, so the Q factor tab has something real-looking to fit."""
    import numpy as np
    wl = np.asarray(wl_nm, dtype=np.float64)
    v = 2.0 * np.exp(-((wl - 1545.0) / 30.0) ** 2)            # ~0 above 1600 nm (fit_ring_Q's DarkRange)
    fsr, lam0 = 1.6, 1529.95
    k_lo, k_hi = math.floor((wl.min() - lam0) / fsr) - 1, math.ceil((wl.max() - lam0) / fsr) + 1
    t = np.ones_like(wl)
    for k in range(k_lo, k_hi + 1):
        rng = random.Random(1000 + k)
        lam = lam0 + k * fsr + rng.uniform(-0.05, 0.05) * (k != 0)
        fwhm = lam / rng.uniform(2.5e5, 3.5e5)
        sel = np.abs(wl - lam) < 60 * fwhm
        t[sel] -= rng.uniform(0.4, 0.8) / (1 + (2 * (wl[sel] - lam) / fwhm) ** 2)
    return v * t


class SimScanner(Scanner):
    """Fake scanner: a short sweep of ring resonances (see simulated_transmission). Detector 1 sees the
    through port (dips), detector 2 the drop port (peaks at the same wavelengths)."""

    def __init__(self):
        self.detector_names = {}
        self.last_result = None
        self._busy = False
        self._recorded = None                       # (begin, end, triangular) of a sweep not fetched yet
        self._lock = threading.RLock()
        self.sweeps = 0
        self.shape = WIDE_SCAN_SAWTOOTH             # shape of the last sweep (tests check the Row keeps sawtooth)

    def open(self, log: LogFn) -> None:
        log("Laser (SIMULATED): DLC pro, CC on, PC on, wavelength 1550.000 nm")
        log("Laser (SIMULATED): recorder channel 1 = Fine In 1; recorder channel 2 = Fine In 2")

    def close(self) -> None:
        pass

    def read_detectors(self) -> Optional[tuple]:
        if self._busy:
            return None
        rng = random.Random()
        return 1.60 + rng.gauss(0, 0.003), 0.021 + rng.gauss(0, 0.001)

    def read_detector_v(self, k: int, timeout_s: float = 5.0) -> float:
        """--sim: proportional to the simulated coupled power (so the bias and the alignment move it)."""
        if k not in (1, 2):
            raise HardwareError(f"there is no detector {k}")
        if self._busy:
            raise HardwareError(f"could not read detector {k}: a scan is running")
        p = sim_world.true_power_w() * (1 + random.gauss(0, 0.003))
        return SIM_DETECTOR_V_PER_W[k - 1] * p + random.gauss(0, 0.0005)

    def sweep(self, begin_nm, end_nm, speed_nm_s, progress, log, abort, triangular=False) -> None:
        if not 0.1 <= speed_nm_s <= 100:
            raise HardwareError("scan speed outside the (simulated) range 0.1-100 nm/s")
        with self._lock:
            self._busy = True
            try:
                self._recorded = None
                self.shape = WIDE_SCAN_TRIANGLE if triangular else WIDE_SCAN_SAWTOOTH   # what a real DLC would keep
                legs = 2 if triangular else 1
                if triangular:
                    log(f"Laser (SIMULATED): Triangle Wide Scan {begin_nm:g} -> {end_nm:g} -> {begin_nm:g} nm at "
                        f"{speed_nm_s:g} nm/s")
                else:
                    log(f"Laser (SIMULATED): Wide Scan {begin_nm:g} -> {end_nm:g} nm at {speed_nm_s:g} nm/s")
                t_total = min(legs * abs(end_nm - begin_nm) / speed_nm_s, 4.0 * legs) * SIM_TIME_SCALE
                t0 = time.monotonic()
                while (frac := (time.monotonic() - t0) / max(t_total, 1e-6)) < 1.0:
                    if abort.is_set():
                        raise Aborted("scan stopped")
                    progress(frac * 0.8, f"Scanning... {int(frac * 100)}%")
                    time.sleep(0.05)
                self._recorded = (begin_nm, end_nm, bool(triangular))
                self.sweeps += 1
            finally:
                self._busy = False

    def fetch(self, progress, log, abort) -> ScanResult:
        with self._lock:
            if self._recorded is None:
                raise HardwareError("no recorded scan to download (sweep first)")
            self._busy = True
            try:
                t0 = time.monotonic()                   # a real download takes a while: SIM_DOWNLOAD_S
                while time.monotonic() - t0 < SIM_DOWNLOAD_S * SIM_TIME_SCALE:
                    if abort.is_set():
                        raise Aborted("download stopped")
                    time.sleep(0.02)
                res = self._scan(*self._recorded, progress, log)
                if self._recorded[2]:
                    check_triangle(res, log)
                res = self._finish(res, log)
                self._recorded = None
                return res
            finally:
                self._busy = False

    def _scan(self, begin_nm, end_nm, triangular, progress, log) -> ScanResult:
        import numpy as np
        wl = np.linspace(begin_nm, end_nm, SIM_SCAN_POINTS)
        if triangular:                                      # and back again, recorded in that order
            wl = np.concatenate((wl, wl[-2::-1]))
        v = simulated_transmission(wl)
        env = 2.0 * np.exp(-((wl - 1545.0) / 30.0) ** 2)
        drop = 0.6 * (env - v)                              # what the through port loses comes out at the drop port
        noise = np.random.default_rng(1)
        v += noise.normal(0, 0.004, wl.size)
        drop += 4.5e-4 + noise.normal(0, 0.002, wl.size)
        wl = wl.astype(np.float32)
        progress(0.9, "Downloading data...")
        res = ScanResult(wl, v.astype(np.float32), drop.astype(np.float32), CSV_COLUMNS)
        log(f"Laser (SIMULATED): downloaded {res.n:,} samples; columns: {', '.join(res.headers)}")
        return res


def make_scanner(sim: bool) -> Scanner:
    return SimScanner() if sim else TopticaScanner()


def format_topas_numbers(values) -> list:
    """Numbers as TOPAS writes them: 8 significant digits, %g style ("1510.0022", "-9.9559315e-05",
    "0"), with exact halfway cases rounded up (away from zero), e.g. 1510.03125 -> "1510.0313".
    Python's % formatting rounds those to even ("1510.0312"), so they are fixed separately.
    Checked against a real TOPAS export: all 5.9 million values identical."""
    import numpy as np
    from decimal import ROUND_HALF_UP, Decimal
    v = np.asarray(values, dtype=np.float64)        # float32 -> float64 is exact
    out = ["%.8g" % x for x in v.tolist()]
    nz = np.isfinite(v) & (v != 0)
    if not nz.any():
        return out
    a = np.abs(np.where(nz, v, 1.0))
    e = np.floor(np.log10(a))
    scaled = a / 10.0 ** (e - 7)                    # 8 digits before the decimal point
    e = np.where(scaled >= 1e8, e + 1, np.where(scaled < 1e7, e - 1, e))
    scaled = a / 10.0 ** (e - 7)
    frac = scaled - np.floor(scaled)
    for i in np.nonzero(nz & (np.abs(frac - 0.5) < 1e-6))[0].tolist():
        d = Decimal(float(v[i]))                      # the exact binary value
        q = d.quantize(Decimal(1).scaleb(d.adjusted() - 7), rounding=ROUND_HALF_UP)
        out[i] = "%.8g" % float(q)
    return out


def write_scan_csv(path: Path, result: ScanResult, progress: Optional[ProgressFn] = None,
                   detectors=(1, 2)) -> None:
    """Save a scan in TOPAS's "Export data" format:
        "CTL Set Wavelength (nm)";"Fine In 1 (V)";"Fine In 2 (V)";
        1510.0022;-0.00063649466;0.0003400183;
    (";" after every value, Windows line endings, no blank line at the end).
    detectors: which detector columns to write, (1, 2) = both (TOPAS's own file), (1,) or (2,) = the
    wavelength and that detector only (e.g. "CTL Set Wavelength (nm)";"Fine In 2 (V)";). A detector the
    laser did not record is left out; nothing left to write raises HardwareError."""
    heads = list(result.headers or CSV_COLUMNS) + list(CSV_COLUMNS[len(result.headers or CSV_COLUMNS):])
    cols, names, missing = [result.wavelength_nm], [heads[0]], []
    for k, data in ((1, result.ch1_v), (2, result.ch2_v)):
        if k not in detectors:
            continue
        if data is None:
            missing.append(k)
            continue
        cols.append(data)
        names.append(heads[k] if len(heads) > k else CSV_COLUMNS[k])
    if len(cols) == 1:
        raise HardwareError(f"nothing to save: detector {' and '.join(map(str, missing))} was not recorded")
    n = min(len(c) for c in cols)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".part")
    with open(tmp, "w", encoding="utf-8", newline="") as f:
        f.write("".join(f'"{name}";' for name in names) + "\r\n")
        for start in range(0, n, CSV_WRITE_CHUNK):
            stop = min(start + CSV_WRITE_CHUNK, n)
            parts = [format_topas_numbers(c[start:stop]) for c in cols]
            f.write("".join(";".join(row) + ";\r\n" for row in zip(*parts)))
            if progress is not None:
                progress(0.92 + 0.08 * stop / n, f"Saving... {stop:,} / {n:,} rows")
    tmp.replace(path)                                 # never leaves a half-written <name>.csv behind


# ------------------------------------------------------------- bias supply --
_NUM_FULL = re.compile(r'^"?\s*([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)\s*[VA]?\s*"?$', re.IGNORECASE)
_HEX_FULL = re.compile(r'^"?\s*(?:0[xX])?([0-9A-Fa-f]{1,8})\s*"?$')
_TRACK_MODES = {1: "independent", 2: "parallel", 3: "series"}


def _number(text: str, what: str = "") -> float:
    """The WHOLE answer must be one number (optionally with V / A). Anything else - e.g. a status word
    "0x0214" read in place of a voltage - means answers have got out of step, and raises ValueError."""
    m = _NUM_FULL.match((text or "").strip())
    if not m:
        raise ValueError(f"answer {text!r}{' to ' + what if what else ''} is not a number")
    return float(m.group(1))


def _hex(text: str) -> int:
    m = _HEX_FULL.match((text or "").strip())
    if not m:
        raise ValueError(f"answer {text!r} to SYSTem:STATus? is not a status word")
    return int(m.group(1), 16)


def _idn(text: str) -> str:
    if "SPD" not in (text or "").upper():
        raise ValueError(f"answer {text!r} to *IDN? is not from a Siglent SPD supply")
    return text


def describe_supply_channel(ch: str, r: dict) -> str:
    """'CH1 ON 4.100 V 0.000 A (CV), set 4.100 V / 0.050 A' from one channel of BiasSupply.read()."""
    state = {True: "ON", False: "OFF", None: "?"}[r.get("on")]
    mode = "" if r.get("cc") is None else (" (CC: current limited!)" if r.get("cc") and r.get("on") else
                                           " (CV)" if r.get("on") else "")
    s = f"{ch} {state} {r['v']:.3f} V {r['a']:.3f} A{mode}"
    if r.get("set_v") is not None:
        s += f", set {r['set_v']:.3f} V / {r['set_a']:.3f} A"
    return s


class BiasSupply:
    """Interface for the DC bias supply; channels are "CH1" and "CH2".

    Backends implement the five primitives (_set, _get_set, _output, _measure, _status). Everything
    the GUI calls is here, so the simulated and the real supply behave the same:
      read()          live voltage / current / output state / CV-CC of both channels
      apply()         send a voltage + current limit and check the supply took them (output unchanged)
      output_on()     apply() first, then switch the output on: it never comes on at an old setting
      set_output()    switch an output on or off
      ensure_bias()   output_on(), wait, then check the measured voltage (used before each scan)
    All calls are serialised by one lock, so the GUI's background readback can run at the same time."""

    channels = SUPPLY_CHANNELS
    model = "supply"

    def __init__(self):
        self.lock = threading.RLock()
        self.set_cache: Dict[str, tuple] = {}       # ch -> (V, A) as the supply reported them
        self.last: dict = {}
        self.idn = ""

    # --- backend primitives
    def open(self, log: LogFn) -> None: ...
    def close(self) -> None: ...
    def _set(self, ch: str, volts: float, amps: float) -> None: ...
    def _get_set(self, ch: str) -> tuple: ...
    def _output(self, ch: str, on: bool) -> None: ...
    def _measure(self, ch: str) -> tuple: ...
    def _status(self) -> Optional[int]: ...

    # --- shared logic
    @staticmethod
    def check_values(volts: float, amps: float) -> None:
        if not 0.0 <= volts <= SUPPLY_MAX_V:
            raise ValueError(f"Voltage must be between 0 and {SUPPLY_MAX_V:g} V (SUPPLY_MAX_V in ln_hardware.py)")
        if not 0.0 < amps <= SUPPLY_MAX_A:
            raise ValueError(f"Current limit must be above 0 and at most {SUPPLY_MAX_A:g} A")

    def _check_channel(self, ch: str) -> None:
        if ch not in self.channels:
            raise HardwareError(f"unknown channel {ch!r} (use {' or '.join(self.channels)})")

    def read(self) -> dict:
        """{"CH1": {v, a, on, cc, set_v, set_a}, "CH2": {...}, "mode": ..., "status": int|None}
        on / cc are None if the supply does not report its status."""
        with self.lock:
            st = self._status()
            out: dict = {"status": st, "mode": None if st is None else _TRACK_MODES.get((st >> 2) & 3, "?")}
            for i, ch in enumerate(self.channels):
                on = None if st is None else bool((st >> (4 + i)) & 1)
                v, a = (0.0, 0.0) if on is False else self._measure(ch)     # an OFF output reads 0 anyway
                sv, sa = self.set_cache.get(ch, (None, None))
                out[ch] = dict(v=v, a=a, set_v=sv, set_a=sa, on=on,
                               cc=None if st is None else bool((st >> i) & 1))
            self.last = out
            return out

    def read_setpoints(self) -> Dict[str, tuple]:
        with self.lock:
            for ch in self.channels:
                self.set_cache[ch] = self._get_set(ch)
            return dict(self.set_cache)

    def apply(self, ch: str, volts: float, amps: float, log: LogFn) -> tuple:
        """Send a voltage and current limit; return what the supply reports back."""
        self._check_channel(ch)
        self.check_values(volts, amps)
        with self.lock:
            for _ in range(2):                           # a command lost in a USB glitch is simply sent again
                self._set(ch, volts, amps)
                sv, sa = self._get_set(ch)
                if abs(sv - volts) <= SUPPLY_SET_TOL and abs(sa - amps) <= SUPPLY_SET_TOL:
                    break
            self.set_cache[ch] = (sv, sa)
        if abs(sv - volts) > SUPPLY_SET_TOL or abs(sa - amps) > SUPPLY_SET_TOL:
            raise HardwareError(f"{ch}: sent {volts:.3f} V / {amps:.3f} A but the supply reports "
                                f"{sv:.3f} V / {sa:.3f} A")
        log(f"Bias supply: {ch} set to {sv:.3f} V, current limit {sa:.3f} A")
        return sv, sa

    def set_output(self, ch: str, on: bool, log: LogFn) -> None:
        self._check_channel(ch)
        bit = 4 + self.channels.index(ch)
        with self.lock:
            for attempt in range(4):
                if attempt in (0, 2):                    # send; if still wrong after 2 checks, send once more
                    self._output(ch, on)
                st = self._status()                      # (the status can lag the command a little)
                if st is None or bool((st >> bit) & 1) == on:
                    break
                time.sleep(0.2)
            else:
                raise HardwareError(f"{ch}: output was told to turn {'ON' if on else 'OFF'} but the supply "
                                    f"reports it {'OFF' if on else 'ON'}")
        log(f"Bias supply: {ch} output {'ON' if on else 'OFF'}")

    def output_on(self, ch: str, volts: float, amps: float, log: LogFn) -> None:
        self.apply(ch, volts, amps, log)
        self.set_output(ch, True, log)

    def ensure_bias(self, ch: str, volts: float, amps: float, settle_s: float, log: LogFn,
                    abort: Optional[threading.Event] = None) -> dict:
        """Set + switch on + wait + check. If the check fails the output is switched OFF again
        (a failed check usually means a short or a wiring problem) and HardwareError is raised."""
        self.output_on(ch, volts, amps, log)
        t_end = time.monotonic() + max(0.0, settle_s)
        while time.monotonic() < t_end:
            if abort is not None and abort.is_set():
                raise Aborted("Stopped by user (bias was switched on)")
            time.sleep(min(0.05, max(0.0, t_end - time.monotonic())))
        r = self.read()[ch]
        tol = max(SUPPLY_V_TOL, 0.01 * volts)
        problem = ""
        if r["on"] is False:
            problem = "the output is OFF"
        elif r["cc"]:
            problem = (f"it is current limiting (CC mode) at {r['a']:.3f} A: something draws more than the "
                       f"{amps:.3f} A limit. Check the wiring / probes for a short")
        elif abs(r["v"] - volts) > tol:
            problem = f"it measures {r['v']:.3f} V instead of {volts:.3f} V"
        if problem:
            try:
                self.set_output(ch, False, log)
                off = " The output was switched OFF again."
            except Exception as e:                       # noqa: BLE001
                off = f" Could not switch it off ({e}): check the supply."
            raise HardwareError(f"bias check failed on {ch}: {problem}.{off}")
        log(f"Bias supply: {ch} checked: {r['v']:.3f} V, {r['a']:.3f} A" +
            ("" if r["cc"] is None else " (CV)"))
        return r

    def summary(self) -> str:
        r = self.last
        if not r:
            return ""
        parts = [describe_supply_channel(ch, r[ch]) for ch in self.channels if ch in r]
        if r.get("mode") and r["mode"] != "independent":
            parts.append(f"mode {r['mode']}")
        return "; ".join(parts)


def find_supplies() -> List[str]:
    """NI-VISA resource strings of every Siglent SPD3303 on USB."""
    import pyvisa
    rm = pyvisa.ResourceManager()
    try:
        names = list(rm.list_resources("USB?*::INSTR"))
    finally:
        rm.close()
    out = []
    for res in names:
        f = res.split("::")
        try:
            ids = (int(f[1], 0), int(f[2], 0))
        except (IndexError, ValueError):
            continue
        if ids in SUPPLY_USB_IDS:
            out.append(res)
    return out


class SiglentSupply(BiasSupply):
    """Siglent SPD3303C (also fine for the SPD3303X / X-E) over SCPI through pyvisa + NI-VISA.

    Commands (SPD3303C quick start, chapter 3): CH1:VOLTage <V>, CH1:CURRent <A>, CH1:VOLTage?,
    CH1:CURRent?, MEASure:VOLTage? CH1, MEASure:CURRent? CH1, OUTPut CH1,ON|OFF, SYSTem:STATus?
    (hex: bit 0/1 = CH1/CH2 CC, bits 2-3 = mode, bit 4/5 = CH1/CH2 output on), *IDN?.
    These supplies answer unreliably if a query is written and read back at once, or if commands
    come too fast, so every query is: write, wait SUPPLY_CMD_GAP_S, read; and commands are spaced by
    the same gap.
    Staying in step: every answer is checked against its question (a number for a voltage, a hex word
    for the status, "SPD" for *IDN?). An answer that arrives too late would otherwise be read as the
    answer to the NEXT question, and from then on every answer would be one behind (seen 2026-11-12 as
    the supply "disconnecting" every minute or two). On a timeout or a wrong-looking answer the link is
    re-synchronised (device clear, read out anything waiting, check *IDN?; if that fails, close and
    re-open the USB session) and the question is asked once more.
    Opened with an exclusive VISA lock, so EasyPowerX cannot talk to it at the same time.
    Connecting only reads; nothing is changed until apply / set_output is called. *RST is never sent."""

    model = "Siglent SPD3303C"

    def __init__(self):
        super().__init__()
        self._rm = self._res = None
        self._t_last = 0.0
        self._status_ok: Optional[bool] = None          # None = not tried yet
        self.resource = ""
        self.glitches = 0                                # re-synchronisations since connect
        self._log: Optional[LogFn] = None
        self._t_note = 0.0
        self._quiet_notes = 0

    # --- low level
    def _note(self, msg: str) -> None:
        """Log link trouble, at most one line per 30 s (the rest is counted)."""
        if self._log is None:
            return
        now = time.monotonic()
        if now - self._t_note >= 30.0:
            extra = f" (+{self._quiet_notes} more since the last note)" if self._quiet_notes else ""
            self._log(f"Bias supply: {msg}{extra}")
            self._t_note, self._quiet_notes = now, 0
        else:
            self._quiet_notes += 1

    def _pause(self) -> None:
        wait = self._t_last + SUPPLY_CMD_GAP_S - time.monotonic()
        if wait > 0:
            time.sleep(wait)

    def _send(self, cmd: str) -> None:
        """One raw write (no recovery)."""
        if self._res is None:
            raise HardwareError("the USB session to the supply is closed")
        self._pause()
        try:
            self._res.write(cmd)
        except Exception as e:
            raise HardwareError(f"could not send {cmd!r} to the supply ({e})") from None
        finally:
            self._t_last = time.monotonic()

    def _ask_raw(self, cmd: str) -> str:
        """One query (no recovery): write, wait, read. On a timeout anything late is read out and dropped."""
        self._send(cmd)
        time.sleep(SUPPLY_CMD_GAP_S)
        try:
            return self._res.read().strip()
        except Exception as e:                           # noqa: BLE001
            if _is_timeout(e):
                self._flush(0.3)
            raise HardwareError(f"the supply did not answer {cmd!r} ({e})") from None
        finally:
            self._t_last = time.monotonic()

    def _flush(self, wait_s: float = 0.2) -> None:
        """Read and drop everything the supply still has waiting (late answers)."""
        res = self._res
        if res is None:
            return
        old = res.timeout
        try:
            res.timeout = int(wait_s * 1000)
            for _ in range(10):
                res.read()
        except Exception:
            pass
        finally:
            try:
                res.timeout = old
            except Exception:
                pass

    def _resync(self, reason: str) -> None:
        """Get back in step after a timeout or an answer that does not fit its question."""
        self.glitches += 1
        self._note(f"link glitch ({reason}); re-synchronising (connection kept)")
        if self._res is not None:
            try:
                self._res.clear()                        # USBTMC device clear: empties the supply's buffers
            except Exception:
                pass
            self._flush()
            time.sleep(0.2)
            try:
                _idn(self._ask_raw("*IDN?"))
                return
            except (HardwareError, ValueError):
                pass
        self._note("still no sensible answer; re-opening the USB connection")
        self._reopen()
        _idn(self._ask_raw("*IDN?"))

    def _write(self, cmd: str) -> None:
        """Write with one recovery attempt (setting a voltage or an output twice is harmless)."""
        try:
            self._send(cmd)
        except HardwareError as e:
            self._resync(str(e))
            self._send(cmd)

    def _ask(self, cmd: str, parse: Callable[[str], object]):
        """Query, check the answer fits the question, and on any trouble re-synchronise and ask once more."""
        try:
            return parse(self._ask_raw(cmd))
        except (HardwareError, ValueError) as e:
            self._resync(f"{cmd}: {e}")
            try:
                return parse(self._ask_raw(cmd))
            except ValueError as e2:
                raise HardwareError(f"the supply's answers are out of step ({e2})") from None

    # --- primitives
    def _set(self, ch: str, volts: float, amps: float) -> None:
        self._write(f"{ch}:VOLTage {volts:.3f}")
        self._write(f"{ch}:CURRent {amps:.3f}")

    def _get_set(self, ch: str) -> tuple:
        return (self._ask(f"{ch}:VOLTage?", _number), self._ask(f"{ch}:CURRent?", _number))

    def _output(self, ch: str, on: bool) -> None:
        self._write(f"OUTPut {ch},{'ON' if on else 'OFF'}")

    def _measure(self, ch: str) -> tuple:
        return (self._ask(f"MEASure:VOLTage? {ch}", _number), self._ask(f"MEASure:CURRent? {ch}", _number))

    def _status(self) -> Optional[int]:
        """SYSTem:STATus? as an int, or None if this supply does not support it. Whether it does is
        decided by the first try (on connect): if that fails it is not asked again, since every
        failed try costs a timeout. Once it has worked, a later failure goes through the normal recovery."""
        if self._status_ok is False:
            return None
        if self._status_ok is None:
            try:
                st = _hex(self._ask_raw("SYSTem:STATus?"))
            except (HardwareError, ValueError):
                self._status_ok = False
                self._flush()
                return None
            self._status_ok = True
            return st
        return self._ask("SYSTem:STATus?", _hex)

    # --- open / close
    def open(self, log: LogFn) -> None:
        import importlib.util
        if importlib.util.find_spec("pyvisa") is None:
            raise HardwareError("pyvisa is not installed (py -3.12 -m pip install pyvisa)")
        address = SUPPLY_ADDRESS.strip()
        if not address:
            try:
                found = find_supplies()
            except Exception as e:                       # noqa: BLE001
                raise HardwareError(f"could not start NI-VISA to look for the supply ({e})") from e
            if not found:
                raise HardwareError("no Siglent SPD3303 found on USB. Is it plugged in (USB socket on the back) and "
                                    "switched on? If NI MAX shows it under another name, put that in SUPPLY_ADDRESS "
                                    "in ln_hardware.py.")
            address = found[0]
            if len(found) > 1:
                log(f"Bias supply: found {len(found)} supplies ({', '.join(found)}); using the first")
        self._open_session(address)
        self._t_last, self._status_ok, self.glitches = 0.0, None, 0
        try:
            try:
                self.idn = self._ask_first_idn()
            except HardwareError:
                raise HardwareError("the supply did not answer *IDN?. Close EasyPowerX (it keeps the USB connection "
                                    "busy), then unplug and re-plug the supply's USB cable (or switch it off and on) "
                                    "and connect again. supply_diagnose.py shows more.") from None
            if "SPD" not in self.idn.upper():
                raise HardwareError(f"{address} is not a Siglent SPD supply (it says {self.idn!r}); "
                                    "set SUPPLY_ADDRESS in ln_hardware.py")
            self._log = log
            f = [x.strip() for x in self.idn.split(",")]
            self.model = f"Siglent {f[1]}" if len(f) > 1 else "Siglent supply"
            log(f"Bias supply: {self.idn} at {address}")
            sp = self.read_setpoints()
            r = self.read()
        except Exception:
            self.close()
            raise
        if r["status"] is None:
            log("Bias supply: NOTE it does not report its status (SYSTem:STATus?), so ON/OFF and CV/CC "
                "cannot be shown; voltages and currents still are")
        for ch in self.channels:
            log("Bias supply: now  " + describe_supply_channel(ch, r[ch]))
            if r[ch]["on"] and sp[ch][0] > SUPPLY_MAX_V:
                log(f"Bias supply: WARNING {ch} is ON at {sp[ch][0]:.3f} V, above this GUI's {SUPPLY_MAX_V:g} V limit")
        if r["mode"] and r["mode"] != "independent":
            log(f"Bias supply: NOTE the supply is in {r['mode']} mode (CH1 and CH2 linked); switch it to "
                "independent on the front panel unless you meant this")
        log("Bias supply: connected; nothing was changed (outputs are as they were)")

    def _ask_first_idn(self) -> str:
        """*IDN? on connect: up to 3 tries, clearing any leftovers in between."""
        last = None
        for _ in range(3):
            try:
                return self._ask_raw("*IDN?")
            except HardwareError as e:
                last = e
                self._flush(0.3)
                time.sleep(0.3)
        raise last if last else HardwareError("no answer to *IDN?")

    def _open_session(self, address: str) -> None:
        try:
            import pyvisa
            from pyvisa import constants, errors
        except ImportError as e:
            raise HardwareError("pyvisa is not installed (py -3.12 -m pip install pyvisa)") from e
        try:
            rm = pyvisa.ResourceManager()
        except Exception as e:                           # noqa: BLE001
            raise HardwareError(f"could not start NI-VISA ({e})") from e
        try:
            res = rm.open_resource(address, access_mode=constants.AccessModes.exclusive_lock, open_timeout=1000)
        except errors.VisaIOError as e:
            rm.close()
            if e.error_code == constants.StatusCode.error_resource_locked:
                raise HardwareError("the supply is being used by another program. Close EasyPowerX (and any other "
                                    "copy of this GUI), then connect again.") from None
            if e.error_code == constants.StatusCode.error_resource_not_found:
                raise HardwareError(f"the supply is not on USB any more ({address}): unplugged or switched off?") from None
            raise HardwareError(f"could not open {address} ({e})") from None
        except Exception as e:                           # noqa: BLE001
            rm.close()
            raise HardwareError(f"could not open {address} ({e})") from e
        res.write_termination = "\n"
        res.read_termination = "\n"
        res.timeout = SUPPLY_TIMEOUT_MS
        self._rm, self._res, self.resource = rm, res, address

    def _reopen(self) -> None:
        self._close_session()
        time.sleep(0.5)
        self._open_session(self.resource)
        self._t_last = 0.0

    def _close_session(self) -> None:
        res, rm = self._res, self._rm
        self._res = self._rm = None
        for obj in (res, rm):
            if obj is not None:
                try:
                    obj.close()
                except Exception:
                    pass

    def close(self) -> None:
        got = self.lock.acquire(timeout=10.0)            # let a running recovery finish first
        try:
            self._log = None
            self._close_session()
        finally:
            if got:
                self.lock.release()


class SimSupply(BiasSupply):
    """Two simulated channels with resistive loads (SIM_SUPPLY_LOAD_OHM; on-chip electrodes draw
    ~nothing). A channel goes into CC when V / R would exceed its current limit."""

    model = "Siglent SPD3303C (SIMULATED)"

    def __init__(self):
        super().__init__()
        self._st = {ch: dict(v=0.0, a=0.1, on=False) for ch in self.channels}
        self._open = False
        self._rng = random.Random(1)

    def _io(self) -> None:
        if not self._open:
            raise HardwareError("bias supply is not connected")
        time.sleep(0.01 * SIM_TIME_SCALE)

    def _out(self, ch: str) -> tuple:
        s = self._st[ch]
        if not s["on"]:
            return 0.0, 0.0, False
        r = SIM_SUPPLY_LOAD_OHM.get(ch, 1e9)
        if s["v"] / r > s["a"]:
            return s["a"] * r, s["a"], True
        return s["v"], s["v"] / r, False

    def open(self, log: LogFn) -> None:
        self._open = True
        self.idn = "Siglent Technologies,SPD3303C,SIMULATED,1.01.01.02"
        log(f"Bias supply (SIMULATED): {self.idn}")
        self.read_setpoints()
        r = self.read()
        for ch in self.channels:
            log("Bias supply: now  " + describe_supply_channel(ch, r[ch]))
        log("Bias supply: connected; nothing was changed (outputs are as they were)")

    def close(self) -> None:
        self._open = False

    def _sync_world(self) -> None:
        st = self._st.get(SIM_BIAS_CHANNEL)
        sim_world.bias_v = st["v"] if st and st["on"] else 0.0

    def _set(self, ch: str, volts: float, amps: float) -> None:
        self._io()
        self._st[ch].update(v=round(volts, 2), a=round(amps, 2))     # 10 mV / 10 mA resolution like the C
        self._sync_world()

    def _get_set(self, ch: str) -> tuple:
        self._io()
        return self._st[ch]["v"], self._st[ch]["a"]

    def _output(self, ch: str, on: bool) -> None:
        self._io()
        self._st[ch]["on"] = bool(on)
        self._sync_world()

    def _measure(self, ch: str) -> tuple:
        self._io()
        v, a, _ = self._out(ch)
        return (round(v + (self._rng.uniform(-0.002, 0.002) if v else 0.0), 3), round(a, 3))

    def _status(self) -> Optional[int]:
        self._io()
        st = 1 << 2                                      # independent
        for i, ch in enumerate(self.channels):
            _, _, cc = self._out(ch)
            st |= (int(cc) << i) | (int(self._st[ch]["on"]) << (4 + i))
        return st


def make_supply(sim: bool) -> BiasSupply:
    return SimSupply() if sim else SiglentSupply()


class SupplyMonitor:
    """Reads the supply every SUPPLY_POLL_S on a background thread (live readback in the GUI).
    It NEVER drops the connection: if the supply stops answering, on_trouble(error, seconds) is called
    and it keeps retrying (every 2, 4, 8 ... up to SUPPLY_RETRY_MAX_S s; each try re-synchronises and if
    needed re-opens the USB session), and on_recovered(seconds) is called once it answers again."""

    def __init__(self, supply: BiasSupply, on_reading: Callable[[dict], None],
                 on_trouble: Callable[[Exception, float], None], on_recovered: Callable[[float], None],
                 period_s: float = SUPPLY_POLL_S):
        self.supply, self.on_reading, self.period_s = supply, on_reading, period_s
        self.on_trouble, self.on_recovered = on_trouble, on_recovered
        self._stop = threading.Event()
        self._wake = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._wake.set()
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(3.0)
        self._thread = None

    def refresh(self) -> None:
        """Read again now (after a change), instead of at the next period."""
        self._wake.set()

    def _run(self) -> None:
        since: Optional[float] = None
        delay = self.period_s
        while not self._stop.is_set():
            try:
                r = self.supply.read()
                if self._stop.is_set():
                    break
                if since is not None:
                    self.on_recovered(time.monotonic() - since)
                    since = None
                self.on_reading(r)
                delay = self.period_s
            except Exception as e:                       # noqa: BLE001
                if self._stop.is_set():
                    break
                if since is None:
                    since, delay = time.monotonic(), 1.0
                self.on_trouble(e, time.monotonic() - since)
                delay = min(SUPPLY_RETRY_MAX_S, delay * 2)
            self._wake.wait(delay)
            self._wake.clear()