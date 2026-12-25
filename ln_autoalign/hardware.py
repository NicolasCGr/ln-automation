"""
Hardware wrappers for the alignment setup.
 
    Axis        one Z825B actuator on a KDC101 controller (pylablib), units = um
    Stage       the X and Y axes together
    PowerMeter  Thorlabs PM100D over VISA/SCPI (pyvisa), units = W
    Sim*        simulated stand-ins so the search logic can be tested with no hardware
 
Use connect(sim=False) to get (stage, power_meter).
"""
import math
import random
import time
 
import config
 
 
class SafetyError(RuntimeError):
    """Raised instead of moving outside the allowed travel window."""
 
 
# ---------------------------------------------------------------------------
# Real hardware
# ---------------------------------------------------------------------------
class Axis:
    """One KDC101 + Z825B. Positions are in um, in the user's sign convention."""
 
    def __init__(self, name, serial, sign=+1):
        from pylablib.devices import Thorlabs  # imported here so --sim works without pylablib
 
        self.name, self.serial, self.sign = name, str(serial), sign
        self._window = None
        # A numeric scale = encoder counts per user unit, so positions come back in um.
        self.dev = Thorlabs.KinesisMotor(self.serial, scale=config.COUNTS_PER_UM)
        try:
            self.model = self.dev.get_device_info().model_no
 
            # Backlash is handled in move_to() (backwards moves overshoot, then approach
            # forwards), so turn the controller's own correction off while we're connected.
            # The original value is restored in close().
            self.backlash_before = self.dev.get_gen_move_parameters().backlash_distance
            self.dev.setup_gen_move(backlash_distance=0)
 
            # Speed cap. Power-up values can differ from what Kinesis shows, so set them.
            vel = self.dev.get_velocity_parameters()
            accel = vel.acceleration if vel.acceleration > 0 else config.ACCELERATION_UM_S2
            self.dev.setup_velocity(acceleration=accel, max_velocity=config.MAX_VELOCITY_UM_S)
 
            # An un-homed KDC101 starts its counter at 0, which is also its lower software
            # limit, so moves below 0 can be refused. Re-label the current spot as
            # COUNTER_OFFSET_UM (no physical motion) so the search has room on both sides.
            self.counter_shifted = False
            offset = getattr(config, "COUNTER_OFFSET_UM", 5000.0)
            if not self.dev.is_homed() and self.dev.get_position() < offset / 2:
                self.dev.set_position_reference(offset)
                self.counter_shifted = True
        except Exception:
            self.dev.close()
            raise
 
    # -- info -----------------------------------------------------------------
    def describe(self):
        vel = self.dev.get_velocity_parameters()
        return (f"{self.name}: {self.model} S/N {self.serial} | pos {self.position():.3f} um | "
                f"vmax {vel.max_velocity:.0f} um/s, accel {vel.acceleration:.0f} um/s^2 | "
                f"controller backlash setting {self.backlash_before:.2f} um (off while connected) | "
                f"status {self.dev.get_status()}"
                + (" | counter re-labelled from 0 (nothing moved)" if self.counter_shifted else ""))
 
    # -- motion ---------------------------------------------------------------
    def position(self):
        return self.sign * self.dev.get_position()
 
    def set_safety_window(self, center, half_width):
        self._window = (center - half_width, center + half_width)
 
    def in_window(self, target):
        return self._window is None or self._window[0] <= target <= self._window[1]
 
    def move_to(self, target):
        """
        Move to `target` (um) and block until the stage has arrived.
        Every move finishes travelling in the controller's forward direction: if the
        target is behind us, go BACKLASH_UM past it first, then come forward. The
        encoder sits on the motor, so it can't see lead-screw backlash; approaching
        from one side is what makes positions repeatable to ~1 um.
        """
        if not self.in_window(target):
            raise SafetyError(f"{self.name}: {target:.2f} um is outside the safety window "
                              f"{self._window[0]:.2f}..{self._window[1]:.2f} um")
        target_dev = self.sign * target
        if target_dev < self.dev.get_position():
            self._raw_move(target_dev - config.BACKLASH_UM)
        return self.sign * self._raw_move(target_dev)
 
    def _raw_move(self, target_dev):
        """Move in controller coordinates and wait. Returns the final controller position."""
        start = self.dev.get_position()
        delta = target_dev - start
        if abs(delta) < 0.5 / config.COUNTS_PER_UM:     # less than half an encoder count
            return start
        self.dev.move_by(delta)    # relative move from the measured position; no homing needed
        t0 = time.time()
        while True:
            time.sleep(0.01)
            moving = self.dev.is_moving()
            pos = self.dev.get_position()
            if not moving and abs(pos - target_dev) <= config.POSITION_TOL_UM:
                return pos
            if time.time() - t0 > config.MOVE_TIMEOUT_S:
                self.stop()
                raise TimeoutError(f"{self.name}: stopped at {self.sign * pos:.3f} um, "
                                   f"target was {self.sign * target_dev:.3f} um")
 
    def move_by(self, delta):
        return self.move_to(self.position() + delta)
 
    def stop(self):
        try:
            self.dev.stop(immediate=True, sync=False)
        except Exception:
            pass
 
    def close(self):
        try:
            self.dev.setup_gen_move(backlash_distance=self.backlash_before)
        except Exception:
            pass
        self.dev.close()
 
 
class PowerMeter:
    """Thorlabs PM100D via SCPI over VISA."""
 
    def __init__(self, address=None, wavelength_nm=None, averages=None):
        import pyvisa
 
        self.rm = pyvisa.ResourceManager()
        self.address = address or find_power_meter(self.rm)
        self.inst = self.rm.open_resource(self.address)
        self.inst.timeout = 5000  # ms
        self.inst.read_termination = "\n"
        self.inst.write_termination = "\n"
        self.idn = self.inst.query("*IDN?").strip()
        self.inst.write(f"SENS:CORR:WAV {wavelength_nm or config.PM_WAVELENGTH_NM}")
        self.inst.write("SENS:POW:UNIT W")
        self.inst.write("SENS:POW:RANG:AUTO ON")
        self.inst.write(f"SENS:AVER:COUN {averages or config.PM_AVERAGES}")
        self.inst.write("CONF:POW")
        self.last_error = self.inst.query("SYST:ERR?").strip()
 
    def describe(self):
        sensor = self.inst.query("SYST:SENS:IDN?").strip()
        wl = float(self.inst.query("SENS:CORR:WAV?"))
        avg = int(float(self.inst.query("SENS:AVER:COUN?")))
        return (f"{self.idn}\n  address: {self.address}\n  sensor: {sensor}\n"
                f"  wavelength {wl:.0f} nm, averaging {avg}, last error: {self.last_error}")
 
    def read(self):
        """One power reading in W (NaN if the meter reports over-range)."""
        value = float(self.inst.query("READ?"))
        return float("nan") if value > 1.0 else value
 
    def close(self):
        self.inst.close()
 
 
def find_power_meter(rm):
    """Return the VISA address of the first Thorlabs PM100-series meter found."""
    resources = rm.list_resources("?*::INSTR")
    for res in resources:
        if "0x1313" not in res.lower():          # Thorlabs USB vendor ID
            continue
        try:
            inst = rm.open_resource(res)
            inst.timeout = 2000
            idn = inst.query("*IDN?")
            inst.close()
            if "PM10" in idn.upper():
                return res
        except Exception:
            continue
    raise RuntimeError(
        "No Thorlabs PM100 found over VISA. Close Optical Power Monitor, check NI-VISA is "
        "installed, and if needed switch the meter to the 'PM100D (NI-VISA)' driver with "
        f"Thorlabs' Power Meter Driver Switcher. VISA resources seen: {resources}")
 
 
class Stage:
    """X and Y axes. Coordinates are in um."""
 
    def __init__(self, x_axis, y_axis):
        self.x, self.y = x_axis, y_axis
        self.axes = {"x": x_axis, "y": y_axis}
 
    def position(self):
        return self.x.position(), self.y.position()
 
    def goto(self, x, y, settle=None):
        self.x.move_to(x)
        self.y.move_to(y)
        time.sleep(config.SETTLE_S if settle is None else settle)
 
    def set_safety_box(self, half_width=None):
        hw = config.MAX_TRAVEL_UM if half_width is None else half_width
        x0, y0 = self.position()
        self.x.set_safety_window(x0, hw)
        self.y.set_safety_window(y0, hw)
        return x0, y0
 
    def stop(self):
        for a in self.axes.values():
            a.stop()
 
    def close(self):
        for a in self.axes.values():
            try:
                a.close()
            except Exception:
                pass
 
 
# ---------------------------------------------------------------------------
# Simulation (no hardware): a row of grating couplers with Gaussian coupling,
# lead-screw backlash, firmware backlash correction and detector noise.
# ---------------------------------------------------------------------------
class SimWorld:
    def __init__(self, seed=None, pitch_um=250.0, n_devices=3, peak_w=60e-6, mode_w_um=7.0,
                 backlash_um=6.0, noise_frac=0.01, floor_w=2e-9):
        rng = random.Random(seed)
        self.rng = rng
        self.mode_w = mode_w_um
        self.floor = floor_w
        self.noise = noise_frac
        self.backlash = backlash_um
        # Chip placed at an unknown offset from where the stage starts.
        # Start within ~30 um of a coupler, as if roughly placed by hand.
        ox, oy = rng.uniform(-30, 30), rng.uniform(-30, 30)
        self.devices = [(ox + k * pitch_um, oy, peak_w * rng.uniform(0.8, 1.2))
                        for k in range(-(n_devices // 2), n_devices // 2 + 1)]
        self.load = {"x": 0.0, "y": 0.0}   # where the stage really is (after backlash)
 
    def true_power(self, x, y):
        p = self.floor
        for dx, dy, pk in self.devices:
            r2 = (x - dx) ** 2 + (y - dy) ** 2
            p += pk * math.exp(-2 * r2 / self.mode_w ** 2)            # coupled light
            p += 0.03 * pk * math.exp(-2 * r2 / (4 * self.mode_w) ** 2)  # scattered halo
        return p
 
    def nearest_device(self, x, y):
        return min(self.devices, key=lambda d: (x - d[0]) ** 2 + (y - d[1]) ** 2)
 
 
class SimAxis:
    def __init__(self, world, name, start=0.0):
        self.world, self.name, self.sign = world, name, +1
        self.model, self.serial = "SIM-KDC101", f"sim-{name}"
        self.motor = start
        world.load[name] = start - world.backlash / 2
        self._window = None
 
    def _drive(self, target):
        self.motor = target
        b = self.world.backlash / 2           # simple lead-screw play model
        load = self.world.load[self.name]
        if self.motor - load > b:
            load = self.motor - b
        elif self.motor - load < -b:
            load = self.motor + b
        self.world.load[self.name] = load
 
    def describe(self):
        return f"{self.name}: simulated axis, pos {self.position():.3f} um"
 
    def position(self):
        return self.motor + self.world.rng.gauss(0, 0.01)
 
    def set_safety_window(self, center, half_width):
        self._window = (center - half_width, center + half_width)
 
    def in_window(self, target):
        return self._window is None or self._window[0] <= target <= self._window[1]
 
    def move_to(self, target):
        if not self.in_window(target):
            raise SafetyError(f"{self.name}: {target:.2f} um outside safety window {self._window}")
        if target < self.motor:                 # same overshoot-then-forward as Axis.move_to
            self._drive(target - config.BACKLASH_UM)
        self._drive(target)
        time.sleep(0.001)
        return self.position()
 
    def move_by(self, delta):
        return self.move_to(self.motor + delta)
 
    def stop(self):
        pass
 
    def close(self):
        pass
 
 
class SimPowerMeter:
    idn = "SIMULATED PM100D"
 
    def __init__(self, world):
        self.world = world
 
    def describe(self):
        return self.idn
 
    def read(self):
        w = self.world
        p = w.true_power(w.load["x"], w.load["y"])
        return p * (1 + w.rng.gauss(0, w.noise)) + w.rng.gauss(0, 0.2e-9)
 
    def close(self):
        pass
 
 
# ---------------------------------------------------------------------------
def connect(sim=False, seed=None, need_stage=True, need_pm=True):
    """Return (stage, power_meter). Either can be None if not requested."""
    if sim:
        world = SimWorld(seed=seed)
        stage = Stage(SimAxis(world, "x"), SimAxis(world, "y")) if need_stage else None
        pm = SimPowerMeter(world) if need_pm else None
        if stage is not None:
            stage.world = world
        return stage, pm
 
    x = y = stage = pm = None
    try:
        if need_stage:
            x = Axis("x", config.X_SERIAL, config.X_SIGN)
            y = Axis("y", config.Y_SERIAL, config.Y_SIGN)
            stage = Stage(x, y)
        if need_pm:
            pm = PowerMeter(config.PM_VISA_ADDRESS)
    except Exception:
        for a in (x, y):
            if a is not None:
                a.close()
        raise
    return stage, pm