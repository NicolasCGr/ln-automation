"""
LN characterization control panel.

Run on the lab PC (Windows, Python 3.12):
    py -3.12 ln_gui.py            # real hardware
    py -3.12 ln_gui.py --sim      # simulated motors, power meter and laser (works anywhere)

Needs:  py -3.12 -m pip install pylablib toptica-lasersdk pyvisa numpy matplotlib
Power meter: a PM100D2 is found through Thorlabs' TLPMX driver (installed with the OPM
software) or NI-VISA; the older PM100D through NI-VISA. Bias supply (Siglent SPD3303C):
NI-VISA + pyvisa. Close the Kinesis GUI, the Thorlabs OPM software and EasyPowerX first:
the GUI needs the motors, the meter and the supply to itself.

Layout
  * header      - Connect / Disconnect for the motors, the power meter, the laser and the bias supply
  * power panel - live PM100D readout and a 30 s trace, always visible
  * Stage       - arrow pad (left/right = X, up/down = forward/backward = Y), step size, speed
  * Optimize    - scan-and-fit centring on the average power peak (moves <= 2 um, spike-proof);
                  remembers every spot it measured and ends within 5 % of the best one
  * Laser scan  - one Wide Scan, saved as <name>.csv in exactly the format of TOPAS's
                  Wide Scan graph -> right-click -> Export data (checked byte-for-byte);
                  optionally switches the bias on (and checks it) before each scan
  * Bias        - SPD3303C CH1 / CH2: set voltage + current limit, output ON / OFF, live readback
  * Row         - a whole row unattended (ln_row.py): optimize -> bias into the target power (power
                  meter) or target detector voltage (Fine In 1 / 2) -> scan -> bias 0 V -> next sample;
                  damaged samples skipped, names kept in step
  * Q factor    - every saved scan fitted with fit_ring_Q (ring_q.py) right after it is saved, in a
                  worker process (ln_qtab.py); one side tab per scan (A0, A1, ...) + "All scans"
  * Detectors   - every saved scan: dips on detector 1 matched to the drop peaks on detector 2
                  (ln_dettab.py, finder from ln_scanview.py); one side tab per scan, Open in viewer

To add a function later: add the hardware call to ln_hardware.py, then a tab/button here
and a `self.run_job(...)` call (see `on_jog` / `on_optimize` / `on_scan` for the pattern).
"""
from __future__ import annotations

import argparse
import collections
import copy
import json
import math
import queue
import re
import threading
import time
import tkinter as tk
import traceback
from datetime import datetime
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from tkinter import font as tkfont

import ln_hardware as hw
import ln_optimizer as opt
import ln_qtab
import ln_dettab
import ln_row
import ln_scanview

HERE = Path(__file__).resolve().parent
SETTINGS_FILE = HERE / "ln_gui_settings.json"
LOG_FILE = HERE / "ln_gui.log"
TRACE_SECONDS = 30.0

DEFAULTS = {
    "step_um": "5.0",
    "speed_mm_s": str(hw.MOTOR_SPEED_MM_S),
    "accel_mm_s2": str(hw.MOTOR_ACCEL_MM_S2),
    "invert_x": False,
    "invert_y": False,
    "pm_wavelength_nm": str(hw.PM_WAVELENGTH_NM),
    "pm_averaging": str(hw.PM_AVERAGING),
    "opt_half_width_um": "5.0",
    "opt_spacing_um": "1.0",
    "opt_readings": "5",
    "opt_max_move_um": "2.0",
    "opt_settle_s": "0.15",
    "opt_lash_um": "8.0",
    "opt_accept_pct": "5",
    "scan_begin_nm": "1510.0",
    "scan_end_nm": "1630.0",
    "scan_speed_nm_s": "12.0",
    "scan_name": "A1",
    "scan_autoinc": False,
    "save_dir": str(HERE / "scans"),
    "det1_name": "",
    "det2_name": "",
    "bias_v_CH1": "4.1",
    "bias_a_CH1": "0.05",
    "bias_v_CH2": "0.0",
    "bias_a_CH2": "0.05",
    "scan_bias": False,
    "scan_bias_ch": "CH1",
    "scan_bias_settle_s": "0.5",
    "scan_bias_off_after": False,
    "scan_save_dets": "both",            # which detector columns go into the saved file: both / 1 / 2
    "scan_shape": "sawtooth",            # Laser scan tab: sawtooth (forward only) / triangle (forward and back)
    "row_overlap": True,                 # Row: optimize the next sample while the last scan downloads + saves
    "row_first": "A0",
    "row_count": "9",
    "row_step_um": "250",
    "row_dir": "Right",
    "row_bias_ch": "CH1",
    "row_bias_from": "3.80",
    "row_bias_to": "4.10",
    "row_bias_step": "0.02",
    "row_bias_settle": "0.5",
    "row_lo_uw": "0.5",
    "row_hi_uw": "1.0",
    "row_damaged_nw": "100",
    "row_skip_oor": False,
    "row_bias_target": "power",          # "power" (power meter) or "voltage" (a detector's input on the DLC pro)
    "row_det": "1",
    "row_lo_v": "1.0",
    "row_hi_v": "2.0",
}

GREY, GREEN, AMBER, RED, BLUE = "#8a9097", "#2e9e4f", "#e0a100", "#d33a2c", "#1f6feb"
ROW_DIRECTIONS = {"Right": ("X", +1), "Left": ("X", -1), "Up": ("Y", +1), "Down": ("Y", -1)}   # as the arrows


# ----------------------------------------------------------------- helpers --
def _arrow_icon(direction: str, color: str, size: int = 22) -> tk.PhotoImage:
    """A filled triangle pointing up / down / left / right, built pixel row by pixel row."""
    img = tk.PhotoImage(width=size, height=size)
    mid = size / 2
    for i in range(size):                       # i = distance from the apex
        half = (i + 0.5) / 2
        a, b = int(round(mid - half)), int(round(mid + half))
        if direction == "up":
            img.put(color, to=(a, i, b, i + 1))
        elif direction == "down":
            img.put(color, to=(a, size - 1 - i, b, size - i))
        elif direction == "left":
            img.put(color, to=(i, a, i + 1, b))
        else:
            img.put(color, to=(size - 1 - i, a, size - i, b))
    return img


def format_power(w: float) -> tuple[str, str]:
    """(value with unit, dBm text) for a power in watts."""
    a = abs(w)
    if a >= 1e-3:
        val = f"{w * 1e3:.3f} mW"
    elif a >= 1e-6:
        val = f"{w * 1e6:.3f} µW"
    else:
        val = f"{w * 1e9:.1f} nW"
    dbm = f"{10 * math.log10(w / 1e-3):.2f} dBm" if w > 0 else "-- dBm"
    return val, dbm


def short_power(w: float) -> str:
    a = abs(w)
    if a >= 1e-3:
        return f"{w * 1e3:.2f} mW"
    if a >= 1e-6:
        return f"{w * 1e6:.2f} µW"
    return f"{w * 1e9:.0f} nW"


_BAD_NAME = re.compile(r'[<>:"/\\|?*\x00-\x1f]')


SAVE_DET_CHOICES = {"both": "Both detectors", "1": "Detector 1 only", "2": "Detector 2 only"}
# Laser scan tab "Shape" (from the grad student's ln_gui_photoref.py). The Row always scans sawtooth.
SCAN_SHAPES = {"sawtooth": "Sawtooth (forward only)", "triangle": "Triangle (forward and back)"}


def saved_columns_text(res) -> str:
    """'wavelength + Fine In 1 + Fine In 2' for the log, from what a (kept) ScanResult holds."""
    cols = ["wavelength"] + [f"Fine In {k}" for k, v in ((1, res.ch1_v), (2, res.ch2_v)) if v is not None]
    return "columns " + " + ".join(cols)


def clean_scan_name(raw: str) -> str:
    """Validate a user-typed scan name; returns it without '.csv'. Raises ValueError."""
    name = raw.strip()
    if name.lower().endswith(".csv"):
        name = name[:-4].strip()
    if not name:
        raise ValueError("Enter a name for the scan (for example A1)")
    if _BAD_NAME.search(name):
        raise ValueError('The scan name cannot contain any of  < > : " / \\ | ? *')
    if name.endswith("."):
        raise ValueError("The scan name cannot end with a dot")
    return name


def next_scan_name(name: str) -> str:
    """A1 -> A2, B09 -> B10, 'chip' -> 'chip_2'."""
    m = re.match(r"^(.*?)(\d+)$", name)
    if m:
        prefix, digits = m.groups()
        return f"{prefix}{int(digits) + 1:0{len(digits)}d}"
    return f"{name}_2"


# ---------------------------------------------------------------------- app --
class App:
    def __init__(self, root: tk.Tk, sim: bool):
        self.root, self.sim = root, sim
        self.axes: dict[str, hw.Axis] | None = None
        self.scanner: hw.Scanner | None = None
        self.meter: hw.PowerMeter | None = None
        self.monitor: hw.PowerMonitor | None = None
        self.supply: hw.BiasSupply | None = None
        self.supply_mon: hw.SupplyMonitor | None = None
        self.supply_op = False                   # a Bias-tab command is being sent
        self.supply_trouble: float | None = None # seconds the supply has not been answering (None = fine)
        self._supply_trouble_logged = 0.0
        self.busy: str | None = None            # None | "connect" | "move" | "optimize" | "scan"
        self.abort = threading.Event()
        self.q: queue.Queue = queue.Queue()      # callables run on the Tk thread
        self.settings = {**DEFAULTS, **self._load_settings()}
        self.trace: collections.deque = collections.deque()
        # every spot the optimizer measured (cleared on motor connect); only with the 2026-11-14 ln_optimizer.py
        self.opt_memory = opt.PositionMemory() if ln_row.NEW_OPTIMIZER else None
        self.max_w: float | None = None
        self._recent: collections.deque = collections.deque(maxlen=5)
        self._meter_applied: tuple | None = None

        root.title("LN Characterization Control" + ("  -  SIMULATION" if sim else ""))
        root.minsize(780, 880)
        root.geometry("800x980")
        self._build()
        self.update_buttons()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.after(50, self._pump)
        self.log("Ready." + (" SIMULATION MODE: no hardware will be touched." if sim else
                             " Connect the motors, the power meter and the laser you need."))

    # ------------------------------------------------------------ settings --
    @staticmethod
    def _load_settings() -> dict:
        try:
            return json.loads(SETTINGS_FILE.read_text())
        except Exception:
            return {}

    def _save_settings(self) -> None:
        try:
            self.settings.update(
                step_um=self.step_var.get(), speed_mm_s=self.speed_var.get(), accel_mm_s2=self.accel_var.get(),
                invert_x=self.inv_x.get(), invert_y=self.inv_y.get(),
                pm_wavelength_nm=self.pm_wl.get(), pm_averaging=self.pm_avg.get(),
                opt_half_width_um=self.opt_half.get(), opt_spacing_um=self.opt_spacing.get(),
                opt_readings=self.opt_readings.get(), opt_max_move_um=self.opt_maxmove.get(),
                opt_settle_s=self.opt_settle.get(), opt_lash_um=self.opt_lash.get(),
                opt_accept_pct=self.opt_accept.get(),
                scan_begin_nm=self.sc_begin.get(), scan_end_nm=self.sc_end.get(),
                scan_speed_nm_s=self.sc_speed.get(), scan_name=self.sc_name.get(),
                scan_autoinc=self.sc_autoinc.get(), save_dir=self.save_dir.get(),
                det1_name=self.det_name[1].get(), det2_name=self.det_name[2].get(),
                scan_bias=self.sc_bias.get(), scan_bias_ch=self.sc_bias_ch.get(),
                scan_bias_settle_s=self.sc_bias_settle.get(), scan_bias_off_after=self.sc_bias_off.get(),
                scan_save_dets=self.sc_save_dets.get(), scan_shape=self._scan_shape(),
                row_overlap=self.row_overlap.get(),
                row_first=self.row_first.get(), row_count=self.row_count.get(), row_step_um=self.row_step.get(),
                row_dir=self.row_dir.get(), row_bias_ch=self.row_bias_ch.get(), row_bias_from=self.row_vfrom.get(),
                row_bias_to=self.row_vto.get(), row_bias_step=self.row_vstep.get(), row_bias_settle=self.row_settle.get(),
                row_lo_uw=self.row_lo.get(), row_hi_uw=self.row_hi.get(), row_damaged_nw=self.row_damaged.get(),
                row_skip_oor=self.row_skip.get(), row_bias_target=self.row_target.get(), row_det=self.row_det.get(),
                row_lo_v=self.row_lo_v.get(), row_hi_v=self.row_hi_v.get(),
                **{f"bias_v_{ch}": self.bias_v[ch].get() for ch in hw.SUPPLY_CHANNELS},
                **{f"bias_a_{ch}": self.bias_a[ch].get() for ch in hw.SUPPLY_CHANNELS},
                **self.qtab.settings(), **self.dettab.settings())
            SETTINGS_FILE.write_text(json.dumps(self.settings, indent=2))
        except Exception:
            pass

    # ------------------------------------------------------------------ UI --
    def _build(self) -> None:
        s = self.settings
        base = tkfont.nametofont("TkDefaultFont")
        fam = base.actual("family")
        style = ttk.Style()
        style.configure("Arrow.TButton", padding=(12, 10))
        style.configure("Run.TButton", font=(fam, 11, "bold"), padding=(16, 8))
        style.configure("Pos.TLabel", font=("Consolas", 12))
        style.configure("Hint.TLabel", foreground=GREY)
        style.configure("TNotebook.Tab", padding=(18, 6), font=(fam, 10, "bold"))
        self._big_font = tkfont.Font(family=fam, size=30, weight="bold")

        outer = ttk.Frame(self.root, padding=10)
        outer.pack(fill="both", expand=True)
        outer.columnconfigure(0, weight=1)
        outer.rowconfigure(3, weight=1)
        outer.rowconfigure(4, weight=1)

        # ---- header: connections
        head = ttk.LabelFrame(outer, text="Connections", padding=(10, 6))
        head.grid(row=0, column=0, sticky="ew")
        for c in range(4):
            head.columnconfigure(c, weight=1, uniform="conn")
        self.led_m, self.btn_motors = self._conn(head, 0, "Motors X / Y", self.on_motors_button)
        self.led_p, self.btn_meter = self._conn(head, 1, "Power meter", self.on_meter_button)
        self.led_l, self.btn_laser = self._conn(head, 2, "Laser", self.on_laser_button)
        self.led_s, self.btn_supply = self._conn(head, 3, "Bias supply", self.on_supply_button)

        # ---- power panel
        pw = ttk.LabelFrame(outer, text="Optical power", padding=(10, 6))
        pw.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        pw.columnconfigure(1, weight=1)
        left = ttk.Frame(pw)
        left.grid(row=0, column=0, sticky="nw", padx=(0, 14))
        self.pw_big = tk.StringVar(value="---")
        self.pw_dbm = tk.StringVar(value="-- dBm")
        self.pw_max = tk.StringVar(value="Max: ---")
        ttk.Label(left, textvariable=self.pw_big, font=self._big_font, width=11, anchor="w").grid(row=0, column=0, columnspan=2, sticky="w")
        ttk.Label(left, textvariable=self.pw_dbm, foreground=GREY, font=(fam, 12)).grid(row=1, column=0, columnspan=2, sticky="w")
        ttk.Label(left, textvariable=self.pw_max, foreground=GREY).grid(row=2, column=0, sticky="w", pady=(6, 0))
        ttk.Button(left, text="Reset max", width=10, command=self._reset_max).grid(row=2, column=1, sticky="e", pady=(6, 0))
        self.canvas = tk.Canvas(pw, height=96, background="#ffffff", highlightthickness=1, highlightbackground="#c9ced4")
        self.canvas.grid(row=0, column=1, sticky="nsew")
        self.canvas.bind("<Configure>", lambda e: self._draw_trace())
        row = ttk.Frame(pw)
        row.grid(row=1, column=0, columnspan=2, sticky="w", pady=(8, 0))
        ttk.Label(row, text="Wavelength").grid(row=0, column=0)
        self.pm_wl = tk.StringVar(value=s["pm_wavelength_nm"])
        e1 = ttk.Entry(row, textvariable=self.pm_wl, width=7, justify="right")
        e1.grid(row=0, column=1, padx=4)
        ttk.Label(row, text="nm").grid(row=0, column=2)
        ttk.Label(row, text="Averaging").grid(row=0, column=3, padx=(18, 0))
        self.pm_avg = tk.StringVar(value=s["pm_averaging"])
        e2 = ttk.Entry(row, textvariable=self.pm_avg, width=6, justify="right")
        e2.grid(row=0, column=4, padx=4)
        ttk.Label(row, text="samples").grid(row=0, column=5)
        for e in (e1, e2):
            e.bind("<Return>", self._apply_meter_settings)
            e.bind("<FocusOut>", self._apply_meter_settings)
        self.btn_meter_info = ttk.Button(row, text="Meter info", command=self.on_meter_info)
        self.btn_meter_info.grid(row=0, column=6, padx=(18, 0))
        self.pm_info = tk.StringVar(value="")
        ttk.Label(pw, textvariable=self.pm_info, style="Hint.TLabel", wraplength=680, justify="left").grid(
            row=2, column=0, columnspan=2, sticky="w", pady=(4, 0))

        # ---- tabs
        self.tabs = ttk.Notebook(outer)
        self.tabs.grid(row=2, column=0, sticky="ew", pady=(10, 0))
        self._build_stage_tab(s)
        self._build_optimize_tab(s)
        self._build_bias_vars(s)
        self._build_scan_tab(s)
        self._build_bias_tab(s)
        self._build_row_tab(s)
        self.qtab = ln_qtab.QTab(self.tabs, s, self.post, self.log)
        self.dettab = ln_dettab.DetTab(self.tabs, s, self.post, self.log, self.root, self._det_names)

        # ---- log
        lg = ttk.LabelFrame(outer, text="Log", padding=6)
        lg.grid(row=3, column=0, sticky="nsew", pady=(10, 0))
        lg.rowconfigure(0, weight=1)
        lg.columnconfigure(0, weight=1)
        self.text = tk.Text(lg, height=7, wrap="word", state="disabled", font=("Consolas", 9), relief="flat")
        sb = ttk.Scrollbar(lg, command=self.text.yview)
        self.text.configure(yscrollcommand=sb.set)
        self.text.grid(row=0, column=0, sticky="nsew")
        sb.grid(row=0, column=1, sticky="ns")
        self.text.tag_configure("err", foreground=RED)
        self.text.tag_configure("dim", foreground=GREY)
        self.text.tag_configure("warn", foreground="#a86f00")

    def _conn(self, parent, col: int, label: str, cmd):
        f = ttk.Frame(parent)
        f.grid(row=0, column=col, sticky="w", padx=(0, 8))
        led = tk.Canvas(f, width=16, height=16, highlightthickness=0)
        led.create_oval(2, 2, 14, 14, fill=GREY, outline="", tags="led")
        led.grid(row=0, column=0, padx=(0, 6))
        ttk.Label(f, text=label).grid(row=0, column=1, padx=(0, 8))
        btn = ttk.Button(f, text="Connect", width=10, command=cmd)
        btn.grid(row=0, column=2)
        return led, btn

    def _build_stage_tab(self, s: dict) -> None:
        tab = ttk.Frame(self.tabs, padding=12)
        self.tabs.add(tab, text="  Stage  ")
        pad = ttk.Frame(tab)
        pad.grid(row=0, column=0, rowspan=2, padx=(4, 28), sticky="n")
        # arrows are drawn as images so they never depend on a font having the glyphs
        self._icons = {d: (_arrow_icon(d, "#222222"), _arrow_icon(d, "#b8b8b8")) for d in ("up", "down", "left", "right")}

        def arrow(direction, axis, sign):
            on, off = self._icons[direction]
            return ttk.Button(pad, style="Arrow.TButton", image=(str(on), "disabled", str(off)),
                              command=lambda: self.on_jog(axis, sign))
        self.arrows = {"up": arrow("up", "Y", +1), "left": arrow("left", "X", -1),
                       "right": arrow("right", "X", +1), "down": arrow("down", "Y", -1)}
        self.arrows["up"].grid(row=0, column=1)
        self.arrows["left"].grid(row=1, column=0)
        self.arrows["right"].grid(row=1, column=2)
        self.arrows["down"].grid(row=2, column=1)
        ttk.Label(pad, text="X / Y", style="Hint.TLabel").grid(row=1, column=1)
        ttk.Label(pad, text="Up / Down = forward / backward (Y)\nLeft / Right = X", style="Hint.TLabel",
                  justify="center").grid(row=3, column=0, columnspan=3, pady=(6, 0))

        side = ttk.Frame(tab)
        side.grid(row=0, column=1, sticky="nw")
        ttk.Label(side, text="Step size").grid(row=0, column=0, sticky="w")
        self.step_var = tk.StringVar(value=s["step_um"])
        ttk.Entry(side, textvariable=self.step_var, width=9, justify="right").grid(row=0, column=1, padx=6)
        ttk.Label(side, text="µm").grid(row=0, column=2, sticky="w")
        ttk.Label(side, text="Speed").grid(row=1, column=0, sticky="w", pady=(8, 0))
        self.speed_var = tk.StringVar(value=s["speed_mm_s"])
        ttk.Entry(side, textvariable=self.speed_var, width=9, justify="right").grid(row=1, column=1, padx=6, pady=(8, 0))
        ttk.Label(side, text="mm/s").grid(row=1, column=2, sticky="w", pady=(8, 0))
        ttk.Label(side, text="Acceleration").grid(row=2, column=0, sticky="w", pady=(4, 0))
        self.accel_var = tk.StringVar(value=s["accel_mm_s2"])
        ttk.Entry(side, textvariable=self.accel_var, width=9, justify="right").grid(row=2, column=1, padx=6, pady=(4, 0))
        ttk.Label(side, text="mm/s²").grid(row=2, column=2, sticky="w", pady=(4, 0))
        self.inv_x = tk.BooleanVar(value=s["invert_x"])
        self.inv_y = tk.BooleanVar(value=s["invert_y"])
        ttk.Checkbutton(side, text="Invert X direction", variable=self.inv_x).grid(row=3, column=0, columnspan=3, sticky="w", pady=(10, 0))
        ttk.Checkbutton(side, text="Invert Y direction", variable=self.inv_y).grid(row=4, column=0, columnspan=3, sticky="w")

        posbox = ttk.Frame(tab)
        posbox.grid(row=1, column=1, columnspan=2, sticky="sw", pady=(12, 0))
        self.pos_x = tk.StringVar(value="X   ---.-- µm")
        self.pos_y = tk.StringVar(value="Y   ---.-- µm")
        self.pos_x_note, self.pos_y_note = tk.StringVar(value=""), tk.StringVar(value="")
        ttk.Label(posbox, textvariable=self.pos_x, style="Pos.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(posbox, textvariable=self.pos_y, style="Pos.TLabel").grid(row=1, column=0, sticky="w")
        ttk.Label(posbox, textvariable=self.pos_x_note, style="Hint.TLabel").grid(row=0, column=1, sticky="w", padx=(10, 0))
        ttk.Label(posbox, textvariable=self.pos_y_note, style="Hint.TLabel").grid(row=1, column=1, sticky="w", padx=(10, 0))
        right = ttk.Frame(tab)
        right.grid(row=0, column=2, sticky="ne", padx=(24, 0))
        self.btn_stop_motion = ttk.Button(right, text="Stop motion", command=self.on_stop)
        self.btn_stop_motion.grid(row=0, column=0, sticky="ew")
        self.btn_home = ttk.Button(right, text="Home motors...", command=self.on_home)
        self.btn_home.grid(row=1, column=0, sticky="ew", pady=(10, 0))
        tab.columnconfigure(2, weight=1)
        ttk.Label(tab, text="Moves are direct and use the speed / acceleration above (lower = slower and smoother).\n"
                            "Home motors drives X and Y back to their reverse end (up to 25 mm), makes that 0 and\n"
                            "then moves both to 12,500 µm (the middle). Positions are then absolute and moves\n"
                            "past either end are refused. Home before the sample goes on; the K-Cubes stay\n"
                            "homed until they lose power.",
                  style="Hint.TLabel", justify="left").grid(row=2, column=0, columnspan=3, sticky="w", pady=(12, 0))

    def _build_optimize_tab(self, s: dict) -> None:
        tab = ttk.Frame(self.tabs, padding=12)
        self.tabs.add(tab, text="  Optimize  ")
        ttk.Label(tab, text="Finds the centre of the AVERAGE coupling peak: scans a line of points in X, fits the "
                            "peak, moves there, then does the same in Y (repeated until it stops moving). Each point "
                            "is the median of several readings, so a single spike is ignored. Every point is reached "
                            "moving the same way (backlash-safe) and no single move is larger than the maximum move."
                            + (" Every measured spot is remembered: a run only ends on a spot within the set % of the "
                               "best power measured, and goes back to a better remembered spot if it has to."
                               if ln_row.NEW_OPTIMIZER else ""),
                  style="Hint.TLabel", wraplength=740, justify="left").grid(row=0, column=0, columnspan=2, sticky="w")
        grid = ttk.Frame(tab)
        grid.grid(row=1, column=0, columnspan=2, sticky="w", pady=(10, 0))
        self.opt_half = tk.StringVar(value=s["opt_half_width_um"])
        self.opt_spacing = tk.StringVar(value=s["opt_spacing_um"])
        self.opt_readings = tk.StringVar(value=s["opt_readings"])
        self.opt_maxmove = tk.StringVar(value=s["opt_max_move_um"])
        self.opt_settle = tk.StringVar(value=s["opt_settle_s"])
        self.opt_lash = tk.StringVar(value=s["opt_lash_um"])
        self.opt_accept = tk.StringVar(value=s["opt_accept_pct"])
        items = (("Scan half-width", self.opt_half, "\u00B5m"), ("Point spacing", self.opt_spacing, "\u00B5m"),
                 ("Readings per point", self.opt_readings, "(median)"), ("Largest single move", self.opt_maxmove, "\u00B5m"),
                 ("Settle time", self.opt_settle, "s"), ("Backlash allowance", self.opt_lash,
                                                         "\u00B5m (raised if needed)" if ln_row.NEW_OPTIMIZER else "\u00B5m"))
        if ln_row.NEW_OPTIMIZER:
            items += (("End within", self.opt_accept, "% of the best power measured"),)
        for i, (lbl, var, unit) in enumerate(items):
            r, c = divmod(i, 2)
            ttk.Label(grid, text=lbl).grid(row=r, column=3 * c, sticky="w", padx=(0 if c == 0 else 28, 6), pady=2)
            ttk.Entry(grid, textvariable=var, width=7, justify="right").grid(row=r, column=3 * c + 1)
            ttk.Label(grid, text=unit).grid(row=r, column=3 * c + 2, sticky="w", padx=(4, 0))

        btns = ttk.Frame(tab)
        btns.grid(row=2, column=0, columnspan=2, sticky="w", pady=(12, 0))
        self.btn_opt = ttk.Button(btns, text="Optimize power", style="Run.TButton", command=self.on_optimize)
        self.btn_opt.grid(row=0, column=0)
        self.btn_opt_stop = ttk.Button(btns, text="Stop", command=self.on_stop)
        self.btn_opt_stop.grid(row=0, column=1, padx=10)
        self.opt_hint = tk.StringVar(value="")
        ttk.Label(btns, textvariable=self.opt_hint, style="Hint.TLabel").grid(row=0, column=2, padx=(6, 0))

        st = ttk.Frame(tab)
        st.grid(row=3, column=0, columnspan=2, sticky="w", pady=(14, 0))
        self.opt_state = tk.StringVar(value="Idle")
        self.opt_power = tk.StringVar(value="Power now / best:  ---")
        self.opt_iter = tk.StringVar(value="Round / spacing:  ---")
        self.opt_moved = tk.StringVar(value="Moved from start:  ---")
        for r, var in enumerate((self.opt_state, self.opt_power, self.opt_iter, self.opt_moved)):
            ttk.Label(st, textvariable=var, style="Pos.TLabel" if r else "TLabel",
                      font=None if r else ("TkDefaultFont", 10, "bold"), wraplength=740 if not r else 0,
                      justify="left").grid(row=r, column=0, sticky="w", pady=1)

        if not ln_row.NEW_OPTIMIZER:
            return                                    # an older ln_optimizer.py: no position memory
        mem = ttk.LabelFrame(tab, text="Remembered positions (this session)", padding=6)
        mem.grid(row=4, column=0, columnspan=2, sticky="ew", pady=(12, 0))
        mem.columnconfigure(0, weight=1)
        self.opt_best = tk.StringVar(value="Nothing remembered yet")
        ttk.Label(mem, textvariable=self.opt_best, wraplength=520, justify="left").grid(row=0, column=0, sticky="w")
        mb = ttk.Frame(mem)
        mb.grid(row=0, column=1, sticky="e")
        self.btn_opt_goto = ttk.Button(mb, text="Go to best", command=self.on_goto_best)
        self.btn_opt_goto.grid(row=0, column=0)
        self.btn_opt_forget = ttk.Button(mb, text="Forget", command=self.on_forget_positions)
        self.btn_opt_forget.grid(row=0, column=1, padx=(6, 0))
        cols = (("run", "Run", 40), ("time", "Time", 70), ("x", "X (µm)", 90), ("y", "Y (µm)", 90),
                ("p", "Ended at", 80), ("best", "Best seen", 80), ("note", "Final check", 300))
        self.opt_runs = ttk.Treeview(mem, columns=[c[0] for c in cols], show="headings", height=4, selectmode="none")
        for key, text, w in cols:
            self.opt_runs.heading(key, text=text, anchor="w")
            self.opt_runs.column(key, width=w, minwidth=36, anchor="w", stretch=key == "note")
        self.opt_runs.tag_configure("warn", foreground="#a86f00")
        self.opt_runs.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(6, 0))

    def _build_scan_tab(self, s: dict) -> None:
        tab = ttk.Frame(self.tabs, padding=12)
        self.tabs.add(tab, text="  Laser scan  ")
        tab.columnconfigure(1, weight=1)
        ttk.Label(tab, text="Scan name").grid(row=0, column=0, sticky="w")
        self.sc_name = tk.StringVar(value=s["scan_name"])
        name_row = ttk.Frame(tab)
        name_row.grid(row=0, column=1, sticky="ew", padx=(8, 0))
        name_row.columnconfigure(0, weight=1)
        ttk.Entry(name_row, textvariable=self.sc_name, font=("TkDefaultFont", 11, "bold")).grid(row=0, column=0, sticky="ew")
        self.sc_autoinc = tk.BooleanVar(value=s["scan_autoinc"])
        ttk.Checkbutton(name_row, text="Next name after saving (A1 -> A2)", variable=self.sc_autoinc).grid(row=0, column=1, padx=(10, 0))
        ttk.Label(tab, text="Save to").grid(row=1, column=0, sticky="w", pady=(8, 0))
        self.save_dir = tk.StringVar(value=s["save_dir"])
        dir_row = ttk.Frame(tab)
        dir_row.grid(row=1, column=1, sticky="ew", padx=(8, 0), pady=(8, 0))
        dir_row.columnconfigure(0, weight=1)
        ttk.Entry(dir_row, textvariable=self.save_dir).grid(row=0, column=0, sticky="ew")
        ttk.Button(dir_row, text="Browse...", command=self.on_browse).grid(row=0, column=1, padx=(6, 0))
        self.sc_preview = tk.StringVar()
        ttk.Label(tab, textvariable=self.sc_preview, style="Hint.TLabel").grid(row=2, column=1, sticky="w", padx=(8, 0), pady=(2, 0))
        for v in (self.sc_name, self.save_dir):
            v.trace_add("write", lambda *_: self._update_preview())
        self._update_preview()

        row = ttk.Frame(tab)
        row.grid(row=3, column=0, columnspan=2, sticky="w", pady=(12, 0))
        self.sc_begin = tk.StringVar(value=s["scan_begin_nm"])
        self.sc_end = tk.StringVar(value=s["scan_end_nm"])
        self.sc_speed = tk.StringVar(value=s["scan_speed_nm_s"])
        line = ttk.Frame(row)
        line.grid(row=0, column=0, sticky="w")
        for col, (lbl, var, unit) in enumerate((("From", self.sc_begin, "nm"), ("to", self.sc_end, "nm"),
                                                ("Speed", self.sc_speed, "nm/s"))):
            ttk.Label(line, text=lbl).grid(row=0, column=3 * col, padx=(0 if col == 0 else 14, 4))
            ttk.Entry(line, textvariable=var, width=8, justify="right").grid(row=0, column=3 * col + 1)
            ttk.Label(line, text=unit).grid(row=0, column=3 * col + 2, padx=(3, 0))
        line = ttk.Frame(row)
        line.grid(row=1, column=0, sticky="w", pady=(6, 0))
        ttk.Label(line, text="Shape").grid(row=0, column=0, padx=(0, 4))
        self.sc_shape = tk.StringVar(value=SCAN_SHAPES.get(s["scan_shape"], SCAN_SHAPES["sawtooth"]))
        ttk.Combobox(line, textvariable=self.sc_shape, values=list(SCAN_SHAPES.values()), width=26,
                     state="readonly").grid(row=0, column=1)
        self.sc_shape_hint = tk.StringVar()
        ttk.Label(line, textvariable=self.sc_shape_hint, style="Hint.TLabel").grid(row=0, column=2, padx=(10, 0))
        for v in (self.sc_shape, self.sc_begin, self.sc_end, self.sc_speed):
            v.trace_add("write", lambda *_: self._update_shape_hint())
        self._update_shape_hint()

        det = ttk.LabelFrame(tab, text="Detectors (DLC pro inputs, both recorded in every scan; name them e.g. through / drop)", padding=(8, 4))
        self.sc_save_dets = tk.StringVar(value=s["scan_save_dets"] if s["scan_save_dets"] in hw.SAVE_DETECTORS
                                         else "both")
        det.grid(row=4, column=0, columnspan=2, sticky="ew", pady=(12, 0))
        self.det_name = {k: tk.StringVar(value=s.get(f"det{k}_name", "")) for k, *_ in hw.DETECTOR_INPUTS}
        self.det_live = {k: tk.StringVar(value="---") for k, *_ in hw.DETECTOR_INPUTS}
        for r_, (k, port, _attr, _code) in enumerate(hw.DETECTOR_INPUTS):
            ttk.Label(det, text=f"Detector {k}:  {port}").grid(row=r_, column=0, sticky="w")
            ttk.Label(det, text="name").grid(row=r_, column=1, sticky="e", padx=(14, 4))
            ttk.Entry(det, textvariable=self.det_name[k], width=14).grid(row=r_, column=2, sticky="w")
            ttk.Label(det, textvariable=self.det_live[k], style="Pos.TLabel", width=12, anchor="e").grid(
                row=r_, column=3, sticky="e", padx=(14, 0))
            self.det_name[k].trace_add("write", lambda *_: self._push_detector_names())
        ttk.Label(det, text="live (V)", style="Hint.TLabel").grid(row=0, column=4, sticky="w", padx=(4, 0))
        sv_row = ttk.Frame(det)
        sv_row.grid(row=len(hw.DETECTOR_INPUTS), column=0, columnspan=5, sticky="w", pady=(6, 0))
        ttk.Label(sv_row, text="Save in the file:").grid(row=0, column=0, sticky="w")
        for i, (key, text) in enumerate(SAVE_DET_CHOICES.items()):
            ttk.Radiobutton(sv_row, text=text, value=key, variable=self.sc_save_dets).grid(
                row=0, column=1 + i, sticky="w", padx=(10 if i == 0 else 8, 0))
        ttk.Label(sv_row, text="(also used by the Row)", style="Hint.TLabel").grid(row=0, column=4, sticky="w",
                                                                                   padx=(10, 0))
        self.sc_save_dets.trace_add("write", lambda *_: self._update_preview())

        bf = ttk.Frame(tab)
        bf.grid(row=5, column=0, columnspan=2, sticky="w", pady=(12, 0))
        self.sc_bias = tk.BooleanVar(value=s["scan_bias"])
        ttk.Checkbutton(bf, text="Bias before each scan:", variable=self.sc_bias).grid(row=0, column=0, sticky="w")
        self.sc_bias_ch = tk.StringVar(value=s["scan_bias_ch"] if s["scan_bias_ch"] in hw.SUPPLY_CHANNELS else "CH1")
        ttk.Combobox(bf, textvariable=self.sc_bias_ch, values=hw.SUPPLY_CHANNELS, width=5,
                     state="readonly").grid(row=0, column=1, padx=6)
        self.sc_bias_desc = tk.StringVar()
        ttk.Label(bf, textvariable=self.sc_bias_desc).grid(row=0, column=2, columnspan=4, sticky="w")
        ttk.Label(bf, text="then wait").grid(row=1, column=0, sticky="e", pady=(4, 0))
        self.sc_bias_settle = tk.StringVar(value=s["scan_bias_settle_s"])
        ttk.Entry(bf, textvariable=self.sc_bias_settle, width=5, justify="right").grid(row=1, column=1, padx=6, pady=(4, 0))
        ttk.Label(bf, text="s before scanning").grid(row=1, column=2, sticky="w", pady=(4, 0))
        self.sc_bias_off = tk.BooleanVar(value=s["scan_bias_off_after"])
        ttk.Checkbutton(bf, text="Turn that output OFF when the scan ends", variable=self.sc_bias_off).grid(
            row=1, column=3, sticky="w", padx=(18, 0), pady=(4, 0))
        for v in [self.sc_bias_ch] + list(self.bias_v.values()) + list(self.bias_a.values()):
            v.trace_add("write", lambda *_: self._update_bias_desc())
        self._update_bias_desc()

        row3 = ttk.Frame(tab)
        row3.grid(row=6, column=0, columnspan=2, sticky="ew", pady=(14, 0))
        row3.columnconfigure(2, weight=1)
        self.btn_scan = ttk.Button(row3, text="Run laser scan", style="Run.TButton", command=self.on_scan)
        self.btn_scan.grid(row=0, column=0)
        self.btn_stop_scan = ttk.Button(row3, text="Stop scan", command=self.on_stop)
        self.btn_stop_scan.grid(row=0, column=1, padx=8)
        self.progress = ttk.Progressbar(row3, maximum=1.0)
        self.progress.grid(row=0, column=2, sticky="ew")
        self.progress_text = tk.StringVar(value="")
        ttk.Label(tab, textvariable=self.progress_text, style="Hint.TLabel").grid(row=7, column=0, columnspan=2, sticky="w", pady=(4, 0))
        vrow = ttk.Frame(tab)
        vrow.grid(row=8, column=0, columnspan=2, sticky="ew")
        vrow.columnconfigure(0, weight=1)
        ttk.Label(vrow, text="Saves in TOPAS's 'Export data' format: every point, wavelength then the detector(s) "
                             "chosen above. Click the plot or 'Open in viewer' to zoom into the last scan.",
                  style="Hint.TLabel", wraplength=420, justify="left").grid(row=0, column=0, sticky="w")
        self._last_scan = None                       # (ScanResult, name) of the last finished scan
        self.btn_view = ttk.Button(vrow, text="Open in viewer", command=self.on_view_scan, state="disabled")
        self.btn_view.grid(row=0, column=1, padx=(8, 0))
        self.btn_view_file = ttk.Button(vrow, text="Open a saved scan...", command=self.on_view_file,
                                        state="normal" if ln_scanview.HAVE_MPL else "disabled")
        self.btn_view_file.grid(row=0, column=2, padx=(6, 0))
        self.scan_plot = None
        if ln_qtab.HAVE_MPL:
            fig = ln_qtab.Figure(figsize=(7.4, 1.4), dpi=100)
            fig.subplots_adjust(left=0.08, right=0.92, top=0.85, bottom=0.27)
            ax1 = fig.add_subplot(111)
            ax2 = ax1.twinx()
            canvas = ln_qtab.FigureCanvasTkAgg(fig, master=tab)
            canvas.get_tk_widget().grid(row=9, column=0, columnspan=2, sticky="nsew", pady=(6, 0))
            tab.rowconfigure(9, weight=1)
            self.scan_plot = (fig, ax1, ax2, canvas)
            canvas.mpl_connect("button_press_event", lambda _e: self.on_view_scan(quiet=True))
            self._draw_scan_plot(None)

    def _build_bias_vars(self, s: dict) -> None:
        """The Bias tab's voltage / limit boxes (made early: the Laser scan tab shows them too)."""
        self.bias_v = {ch: tk.StringVar(value=s[f"bias_v_{ch}"]) for ch in hw.SUPPLY_CHANNELS}
        self.bias_a = {ch: tk.StringVar(value=s[f"bias_a_{ch}"]) for ch in hw.SUPPLY_CHANNELS}

    def _build_bias_tab(self, s: dict) -> None:
        tab = ttk.Frame(self.tabs, padding=12)
        self.tabs.add(tab, text="  Bias  ")
        self.bias_title = tk.StringVar(value="DC bias supply (Siglent SPD3303C): not connected")
        ttk.Label(tab, textvariable=self.bias_title, font=("TkDefaultFont", 10, "bold")).grid(row=0, column=0, sticky="w")
        g = ttk.Frame(tab)
        g.grid(row=1, column=0, sticky="w", pady=(10, 0))
        for col, text in ((1, "Set voltage"), (3, "Current limit"), (6, "Output"), (9, "Measured")):
            ttk.Label(g, text=text, style="Hint.TLabel").grid(row=0, column=col, columnspan=2 if col in (1, 3) else 3,
                                                              sticky="w", padx=(16, 0) if col == 9 else 0)
        self.bias_led, self.bias_meas, self.bias_btns = {}, {}, {}
        for r, ch in enumerate(hw.SUPPLY_CHANNELS, start=1):
            ttk.Label(g, text=ch, font=("TkDefaultFont", 11, "bold")).grid(row=r, column=0, padx=(0, 12), pady=5)
            ttk.Entry(g, textvariable=self.bias_v[ch], width=7, justify="right").grid(row=r, column=1)
            ttk.Label(g, text="V").grid(row=r, column=2, sticky="w", padx=(3, 16))
            ttk.Entry(g, textvariable=self.bias_a[ch], width=7, justify="right").grid(row=r, column=3)
            ttk.Label(g, text="A").grid(row=r, column=4, sticky="w", padx=(3, 10))
            b_apply = ttk.Button(g, text="Apply", width=7, command=lambda ch=ch: self.on_bias_apply(ch))
            b_apply.grid(row=r, column=5, padx=(0, 18))
            led = tk.Canvas(g, width=16, height=16, highlightthickness=0)
            led.create_oval(2, 2, 14, 14, fill=GREY, outline="", tags="led")
            led.grid(row=r, column=6, padx=(0, 6))
            b_on = ttk.Button(g, text="ON", width=5, command=lambda ch=ch: self.on_bias_output(ch, True))
            b_on.grid(row=r, column=7)
            b_off = ttk.Button(g, text="OFF", width=5, command=lambda ch=ch: self.on_bias_output(ch, False))
            b_off.grid(row=r, column=8, padx=(4, 0))
            self.bias_meas[ch] = tk.StringVar(value="---")
            ttk.Label(g, textvariable=self.bias_meas[ch], style="Pos.TLabel", width=24).grid(row=r, column=9, sticky="w", padx=(16, 0))
            self.bias_led[ch], self.bias_btns[ch] = led, (b_apply, b_on, b_off)
        self.bias_setinfo = tk.StringVar(value="")
        ttk.Label(tab, textvariable=self.bias_setinfo, style="Hint.TLabel", wraplength=700, justify="left").grid(
            row=2, column=0, sticky="w", pady=(6, 0))
        for v in list(self.bias_v.values()) + list(self.bias_a.values()):
            v.trace_add("write", lambda *_: self._show_supply(self.supply.last if self.supply else {}))
        ttk.Label(tab, text=f"Apply sends the voltage and current limit without switching the output. ON always sends them "
                            f"first, so an output never comes on at an old setting; OFF works at any time. The GUI never "
                            f"sets more than {hw.SUPPLY_MAX_V:g} V (SUPPLY_MAX_V in ln_hardware.py). Connecting, "
                            f"disconnecting and closing the GUI leave the outputs as they are. Close EasyPowerX first.",
                  style="Hint.TLabel", wraplength=700, justify="left").grid(row=3, column=0, sticky="w", pady=(12, 0))

    def _build_row_tab(self, s: dict) -> None:
        tab = self.row_tab = ttk.Frame(self.tabs, padding=12)
        self.tabs.add(tab, text="  Row  ")
        tab.columnconfigure(0, weight=1)
        ttk.Label(tab, text="Start with the fibre on the first sample. Each sample: optimize, bias until the power "
                            "meter or a detector reads inside its target, laser scan, bias to 0 V, move on. A damaged sample is skipped but keeps its name "
                            "(A2 damaged: the next file is still A3).",
                  style="Hint.TLabel", wraplength=740, justify="left").grid(row=0, column=0, sticky="w")
        g = ttk.Frame(tab)
        g.grid(row=1, column=0, sticky="w", pady=(8, 0))
        E = lambda var, w=6: ttk.Entry(g, textvariable=var, width=w, justify="right")
        L = lambda text, **kw: ttk.Label(g, text=text, **kw)
        self.row_first = tk.StringVar(value=s["row_first"])
        self.row_count = tk.StringVar(value=s["row_count"])
        self.row_step = tk.StringVar(value=s["row_step_um"])
        self.row_dir = tk.StringVar(value=s["row_dir"] if s["row_dir"] in ROW_DIRECTIONS else "Right")
        self.row_bias_ch = tk.StringVar(value=s["row_bias_ch"] if s["row_bias_ch"] in hw.SUPPLY_CHANNELS else "CH1")
        self.row_vfrom, self.row_vto = tk.StringVar(value=s["row_bias_from"]), tk.StringVar(value=s["row_bias_to"])
        self.row_vstep, self.row_settle = tk.StringVar(value=s["row_bias_step"]), tk.StringVar(value=s["row_bias_settle"])
        self.row_lo, self.row_hi = tk.StringVar(value=s["row_lo_uw"]), tk.StringVar(value=s["row_hi_uw"])
        self.row_damaged = tk.StringVar(value=s["row_damaged_nw"])
        self.row_skip = tk.BooleanVar(value=s["row_skip_oor"])
        self.row_overlap = tk.BooleanVar(value=bool(s["row_overlap"]))
        self.row_target = tk.StringVar(value=s["row_bias_target"] if s["row_bias_target"] in ln_row.BIAS_TARGETS
                                       else "power")
        self.row_det = tk.StringVar(value=s["row_det"] if s["row_det"] in ("1", "2") else "1")
        self.row_lo_v, self.row_hi_v = tk.StringVar(value=s["row_lo_v"]), tk.StringVar(value=s["row_hi_v"])
        pad = dict(pady=3)
        L("First sample").grid(row=0, column=0, sticky="w", **pad)
        ttk.Entry(g, textvariable=self.row_first, width=8, font=("TkDefaultFont", 10, "bold")).grid(row=0, column=1, sticky="w", **pad)
        L("samples in the row").grid(row=0, column=3, columnspan=2, sticky="e", padx=(14, 4))
        E(self.row_count, 4).grid(row=0, column=5, sticky="w")
        self.row_names = tk.StringVar()
        L("", textvariable=self.row_names, style="Hint.TLabel").grid(row=0, column=6, columnspan=6, sticky="w", padx=(10, 0))
        L("Next sample").grid(row=1, column=0, sticky="w", **pad)
        E(self.row_step, 8).grid(row=1, column=1, sticky="w", **pad)
        L("µm").grid(row=1, column=2, sticky="w", padx=(3, 0))
        ttk.Combobox(g, textvariable=self.row_dir, values=list(ROW_DIRECTIONS), width=6, state="readonly").grid(
            row=1, column=3, columnspan=2, sticky="w", padx=(14, 0))
        L("(same directions as the Stage arrows)", style="Hint.TLabel").grid(row=1, column=5, columnspan=7, sticky="w", padx=(10, 0))
        L("Bias").grid(row=2, column=0, sticky="w", **pad)
        ttk.Combobox(g, textvariable=self.row_bias_ch, values=hw.SUPPLY_CHANNELS, width=5, state="readonly").grid(
            row=2, column=1, sticky="w", **pad)
        L("from").grid(row=2, column=3, sticky="e", padx=(14, 4))
        E(self.row_vfrom).grid(row=2, column=4, sticky="w")
        L("to").grid(row=2, column=5, sticky="e", padx=(6, 4))
        E(self.row_vto).grid(row=2, column=6, sticky="w")
        L("V in steps of").grid(row=2, column=7, sticky="w", padx=(4, 4))
        E(self.row_vstep, 5).grid(row=2, column=8, sticky="w")
        L("V, wait").grid(row=2, column=9, sticky="w", padx=(4, 4))
        E(self.row_settle, 4).grid(row=2, column=10, sticky="w")
        L("s").grid(row=2, column=11, sticky="w", padx=(3, 0))
        ttk.Radiobutton(g, text="Target power", value="power", variable=self.row_target).grid(
            row=3, column=0, sticky="w", **pad)
        self.row_w_lo, self.row_w_hi = E(self.row_lo), E(self.row_hi)
        self.row_w_lo.grid(row=3, column=1, sticky="w", **pad)
        L("to").grid(row=3, column=3, sticky="e", padx=(14, 4))
        self.row_w_hi.grid(row=3, column=4, sticky="w")
        L("µW").grid(row=3, column=5, sticky="w", padx=(3, 0))
        L("(power meter)", style="Hint.TLabel").grid(row=3, column=6, columnspan=6, sticky="w", padx=(10, 0))
        ttk.Radiobutton(g, text="Target voltage", value="voltage", variable=self.row_target).grid(
            row=4, column=0, sticky="w", **pad)
        self.row_w_lov, self.row_w_hiv = E(self.row_lo_v), E(self.row_hi_v)
        self.row_w_lov.grid(row=4, column=1, sticky="w", **pad)
        L("to").grid(row=4, column=3, sticky="e", padx=(14, 4))
        self.row_w_hiv.grid(row=4, column=4, sticky="w")
        L("V on").grid(row=4, column=5, sticky="w", padx=(3, 0))
        self.row_w_det = ttk.Combobox(g, textvariable=self.row_det, values=("1", "2"), width=3, state="readonly")
        self.row_w_det.grid(row=4, column=6, sticky="w", padx=(4, 0))
        self.row_det_label = tk.StringVar()
        L("", textvariable=self.row_det_label, style="Hint.TLabel").grid(row=4, column=7, columnspan=5, sticky="w",
                                                                       padx=(6, 0))
        ttk.Checkbutton(g, text="Skip the scan if no bias voltage gets there", variable=self.row_skip).grid(
            row=5, column=1, columnspan=11, sticky="w", **pad)
        L("Damaged below").grid(row=6, column=0, sticky="w", **pad)
        E(self.row_damaged).grid(row=6, column=1, sticky="w", **pad)
        L("nW").grid(row=6, column=2, sticky="w", padx=(3, 0))
        L("(power meter; it first looks ±5 µm around a sample that arrives below this)",
          style="Hint.TLabel").grid(row=6, column=3, columnspan=9, sticky="w", padx=(14, 0))
        ttk.Checkbutton(g, text="Save each scan while moving to and optimizing the next sample (faster)",
                        variable=self.row_overlap).grid(row=7, column=0, columnspan=12, sticky="w", **pad)
        for v in (self.row_target, self.row_det, *self.det_name.values()):
            v.trace_add("write", lambda *_: self._update_row_target())
        self._update_row_target()
        self.row_info = tk.StringVar()
        ttk.Label(tab, textvariable=self.row_info, style="Hint.TLabel", wraplength=740, justify="left").grid(
            row=2, column=0, sticky="w", pady=(4, 0))
        for v in (self.row_first, self.row_count, self.row_bias_ch, self.sc_begin, self.sc_end, self.sc_speed,
                  self.save_dir, self.sc_save_dets, self.sc_shape,
                  self.bias_a[hw.SUPPLY_CHANNELS[0]], self.bias_a[hw.SUPPLY_CHANNELS[1]]):
            v.trace_add("write", lambda *_: self._update_row_info())

        bar = ttk.Frame(tab)
        bar.grid(row=3, column=0, sticky="ew", pady=(10, 0))
        bar.columnconfigure(3, weight=1)
        self.btn_row = ttk.Button(bar, text="Run row", style="Run.TButton", command=self.on_row)
        self.btn_row.grid(row=0, column=0)
        self.btn_row_stop = ttk.Button(bar, text="Stop", command=self.on_stop)
        self.btn_row_stop.grid(row=0, column=1, padx=8)
        self.row_hint = tk.StringVar(value="")
        ttk.Label(bar, textvariable=self.row_hint, style="Hint.TLabel").grid(row=0, column=2, padx=(4, 8))
        self.row_progress = ttk.Progressbar(bar, maximum=1.0)
        self.row_progress.grid(row=0, column=3, sticky="ew")
        self.row_status = tk.StringVar(value="")
        ttk.Label(tab, textvariable=self.row_status, font=("TkDefaultFont", 10, "bold")).grid(row=4, column=0, sticky="w", pady=(6, 2))
        cols = (("sample", "Sample", 60), ("result", "Result", 190), ("opt", "Optimized", 85), ("bias", "Bias", 60),
                ("biased", "Biased", 85), ("after", "After scan", 85), ("file", "File / note", 190))
        self.row_tree = ttk.Treeview(tab, columns=[c[0] for c in cols], show="headings", height=9, selectmode="none")
        for key, text, w in cols:
            self.row_tree.heading(key, text=text, anchor="w")
            self.row_tree.column(key, width=w, minwidth=40, anchor="w", stretch=key in ("result", "file"))
        self.row_tree.tag_configure("bad", foreground=RED)
        self.row_tree.tag_configure("warn", foreground="#a86f00")
        self.row_tree.tag_configure("run", foreground=BLUE)
        self.row_tree.grid(row=5, column=0, sticky="ew")
        self._update_row_info()

    def _row_names(self) -> list[str]:
        first = clean_scan_name(self.row_first.get())
        n = int(self._number(self.row_count, "Samples in the row", 1, 50))
        names = [first]
        while len(names) < n:
            names.append(clean_scan_name(next_scan_name(names[-1])))
        return names

    def _update_row_info(self) -> None:
        try:
            names = self._row_names()
            self.row_names.set(f"{names[0]} ... {names[-1]}" if len(names) > 1 else names[0])
        except ValueError as e:
            self.row_names.set(str(e))
        try:
            limit = self._bias_values(self.row_bias_ch.get())[1]
            lim = f"current limit {limit:g} A (Bias tab)"
        except (ValueError, KeyError):
            lim = "current limit: set it on the Bias tab"
        self.row_info.set(f"Scans {self.sc_begin.get()}-{self.sc_end.get()} nm at {self.sc_speed.get()} nm/s into "
                          f"{self.save_dir.get() or '(choose a folder on the Laser scan tab)'}; optimizing uses the "
                          f"Optimize tab settings; bias {lim}. Files keep "
                          f"{ {'both': 'both detectors', '1': 'detector 1 only', '2': 'detector 2 only'}.get(self.sc_save_dets.get(), 'both detectors') } "
                          f"(Laser scan tab). A summary row_<first>-<last>_<date>.csv is saved there too."
                          + (" The Row always scans forward only (sawtooth), whatever the Laser scan tab's Shape."
                             if self._scan_shape() == "triangle" else "")
                          + (" The detector is read with the laser parked at its set wavelength, as the power meter "
                             "is: park it off a resonance." if self.row_target.get() == "voltage" else ""))

    def _update_row_target(self) -> None:
        """Enable the boxes of the chosen bias target (power meter or detector voltage)."""
        volt = self.row_target.get() == "voltage"
        for w in (self.row_w_lo, self.row_w_hi):
            w.configure(state="disabled" if volt else "normal")
        for w in (self.row_w_lov, self.row_w_hiv):
            w.configure(state="normal" if volt else "disabled")
        self.row_w_det.configure(state="readonly" if volt else "disabled")
        try:
            k = int(self.row_det.get())
            port = hw.DETECTOR_INPUTS[k - 1][1]
            name = self.det_name[k].get().strip()
            self.row_det_label.set(f"detector {k} ({port}{', ' + name if name else ''})")
        except (ValueError, IndexError, KeyError):
            self.row_det_label.set("")
        if hasattr(self, "row_info"):
            self._update_row_info()

    def _led(self, led: tk.Canvas, color: str) -> None:
        led.itemconfigure("led", fill=color)

    def _scan_shape(self) -> str:
        """'sawtooth' or 'triangle' (the Laser scan tab's Shape)."""
        return next((k for k, t in SCAN_SHAPES.items() if t == self.sc_shape.get()), "sawtooth")

    def _update_shape_hint(self) -> None:
        tri = self._scan_shape() == "triangle"
        try:
            b, e, sp = (float(v.get().replace(",", ".")) for v in (self.sc_begin, self.sc_end, self.sc_speed))
            d = abs(e - b) / sp * (2 if tri else 1)
            t = f"~{d:.0f} s" if d >= 10 else f"~{d:.1f} s"
        except (ValueError, ZeroDivisionError):
            t = ""
        if tri:
            self.sc_shape_hint.set(f"{self.sc_begin.get()} -> {self.sc_end.get()} -> {self.sc_begin.get()} nm, {t}, "
                                   "2x the rows; not Q-fitted")
        else:
            self.sc_shape_hint.set(f"{self.sc_begin.get()} -> {self.sc_end.get()} nm, {t}")

    def _update_preview(self) -> None:
        try:
            name = clean_scan_name(self.sc_name.get())
            sd = getattr(self, "sc_save_dets", None)
            what = {"both": "wavelength, detector 1, detector 2", "1": "wavelength, detector 1",
                    "2": "wavelength, detector 2"}.get(sd.get() if sd is not None else "both", "")
            self.sc_preview.set(f"Will be saved as  {Path(self.save_dir.get().strip() or '.') / (name + '.csv')}"
                                f"   ({what})")
        except ValueError as e:
            self.sc_preview.set(str(e))

    # ---------------------------------------------------------- plumbing --
    def log(self, msg: str, tag: str | None = None) -> None:
        """Safe from any thread."""
        stamp = datetime.now().strftime("%H:%M:%S")
        line = f"{stamp}  {msg}\n"
        try:
            with LOG_FILE.open("a", encoding="utf-8") as f:
                f.write(f"{datetime.now():%Y-%m-%d} {line}")
        except OSError:
            pass
        self.q.put(lambda: self._append(line, tag))

    def _append(self, line: str, tag: str | None) -> None:
        self.text.configure(state="normal")
        self.text.insert("end", line, tag or ())
        self.text.see("end")
        self.text.configure(state="disabled")

    def _pump(self) -> None:
        try:
            while True:
                try:
                    fn = self.q.get_nowait()
                except queue.Empty:
                    break
                try:
                    fn()
                except Exception:                       # one bad update must not stop the pump
                    try:
                        with LOG_FILE.open("a", encoding="utf-8") as f:
                            f.write(traceback.format_exc())
                    except OSError:
                        pass
        finally:
            self.root.after(50, self._pump)

    def post(self, fn) -> None:
        self.q.put(fn)

    def set_progress(self, frac: float, text: str) -> None:
        def apply():
            self.progress["value"] = frac
            self.progress_text.set(text)
        self.post(apply)

    def update_buttons(self) -> None:
        idle = self.busy is None
        motors, laser, meter = self.axes is not None, self.scanner is not None, self.meter is not None
        st = lambda ok: "normal" if ok else "disabled"
        for b in self.arrows.values():
            b.configure(state=st(motors and idle))
        self.btn_scan.configure(state=st(laser and idle))
        self.btn_opt.configure(state=st(motors and meter and idle))
        self.btn_stop_motion.configure(state=st(self.busy in ("move", "home")))
        self.btn_home.configure(state=st(motors and idle))
        self.btn_stop_scan.configure(state=st(self.busy == "scan"))
        self.btn_opt_stop.configure(state=st(self.busy == "optimize"))
        if self.opt_memory is not None:
            self.btn_opt_goto.configure(state=st(motors and meter and idle and len(self.opt_memory) > 0))
            self.btn_opt_forget.configure(state=st(idle and len(self.opt_memory) > 0))
        self.btn_meter_info.configure(state=st(meter))
        supply = self.supply is not None
        for btn, on in ((self.btn_motors, motors), (self.btn_meter, meter), (self.btn_laser, laser),
                        (self.btn_supply, supply)):
            btn.configure(text="Disconnect" if on else "Connect", state=st(idle))
        for b_apply, b_on, b_off in self.bias_btns.values():
            b_apply.configure(state=st(supply and not self.supply_op))
            b_on.configure(state=st(supply and not self.supply_op))
            b_off.configure(state=st(supply))                # OFF is always available
        self._led(self.led_m, GREEN if motors else GREY)
        self._led(self.led_p, GREEN if meter else GREY)
        self._led(self.led_l, GREEN if laser else GREY)
        self._led(self.led_s, (AMBER if self.supply_trouble is not None else GREEN) if supply else GREY)
        if self.busy in ("move", "home"):
            self._led(self.led_m, AMBER)
        elif self.busy == "optimize":
            self._led(self.led_m, AMBER)
        elif self.busy == "scan":
            self._led(self.led_l, AMBER)
        need = [n for n, ok in (("motors", motors), ("power meter", meter)) if not ok]
        self.opt_hint.set("" if not need else "Connect the " + " and the ".join(need) + " first")
        need_row = [n for n, ok in (("motors", motors), ("power meter", meter), ("laser", laser),
                                    ("bias supply", supply)) if not ok]
        self.btn_row.configure(state=st(not need_row and idle))
        self.btn_row_stop.configure(state=st(self.busy == "row"))
        self.row_hint.set("" if not need_row else "Connect the " + ", ".join(need_row) + " first")
        if self.busy == "row":
            self._led(self.led_m, AMBER)
            self._led(self.led_l, AMBER)

    def run_job(self, kind: str, work, done=None) -> None:
        """Run work() on a thread. done(result, exc) is called on the Tk thread."""
        if self.busy:
            return
        self.abort.clear()
        self.busy = kind
        self.update_buttons()

        def runner():
            result, exc = None, None
            try:
                result = work()
            except hw.Aborted as e:
                exc = e
                self.log(str(e))
            except Exception as e:                       # noqa: BLE001 - shown to the user
                exc = e
                self.log(f"ERROR: {e}", "err")

            def finish():
                self.busy = None
                if done:
                    done(result, exc)
                self.update_buttons()
            self.post(finish)

        threading.Thread(target=runner, daemon=True).start()

    def _number(self, var: tk.StringVar, what: str, lo: float, hi: float) -> float:
        try:
            v = float(var.get().replace(",", "."))
        except ValueError:
            raise ValueError(f"{what}: '{var.get()}' is not a number") from None
        if not lo <= v <= hi:
            raise ValueError(f"{what} must be between {lo:g} and {hi:g}")
        return v

    def _fail(self, e: Exception) -> None:
        self.log(str(e), "err")
        self.root.bell()

    def _motion_values(self) -> tuple[float, float]:
        return (self._number(self.speed_var, "Speed", 0.005, hw.MOTOR_SPEED_LIMIT_MM_S),
                self._number(self.accel_var, "Acceleration", 0.01, hw.MOTOR_ACCEL_LIMIT_MM_S2))

    # ------------------------------------------------------- power display --
    def _power_cb(self, t: float, w: float) -> None:
        """Called from the monitor thread or a job thread."""
        self.q.put(lambda: self._on_power(t, w))

    def _on_power(self, t: float, w: float) -> None:
        if self.meter is None:
            return
        self.trace.append((t, w))
        while self.trace and t - self.trace[0][0] > TRACE_SECONDS:
            self.trace.popleft()
        val, dbm = format_power(w)
        self.pw_big.set(val)
        self.pw_dbm.set(dbm)
        self._recent.append(w)                 # Max follows a 5-reading median: one spike cannot set it
        med = sorted(self._recent)[len(self._recent) // 2]
        if len(self._recent) >= 3 and (self.max_w is None or med > self.max_w):
            self.max_w = med
            self.pw_max.set(f"Max: {short_power(med)}")
        self._draw_trace()

    def _reset_max(self) -> None:
        self.max_w = None
        self._recent.clear()
        self.pw_max.set("Max: ---")

    def _clear_power(self) -> None:
        self.pm_info.set("")
        self.trace.clear()
        self._recent.clear()
        self.max_w = None
        self.pw_big.set("---")
        self.pw_dbm.set("-- dBm")
        self.pw_max.set("Max: ---")
        self._draw_trace()

    def _draw_trace(self) -> None:
        c = self.canvas
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        pts = list(self.trace)
        if len(pts) < 2 or w < 60:
            c.create_text(w / 2, h / 2, text="no power data", fill=GREY)
            return
        left, right, top, bottom = 62, 8, 8, 8
        t1 = pts[-1][0]
        t0 = t1 - TRACE_SECONDS
        ys = [p for _, p in pts]
        lo, hi = min(ys), max(ys)
        pad = (hi - lo) * 0.1 or abs(hi) * 0.01 or 1e-9
        lo, hi = (max(lo - pad, 0.0) if lo >= 0 else lo - pad), hi + pad     # no negative axis for a positive signal
        coords = []
        for t, p in pts:
            coords += [left + (t - t0) / TRACE_SECONDS * (w - left - right),
                       top + (hi - p) / (hi - lo) * (h - top - bottom)]
        c.create_line(left, top, left, h - bottom, fill="#d5d9de")
        c.create_text(left - 6, top + 2, text=short_power(hi), anchor="e", fill=GREY, font=("TkDefaultFont", 8))
        c.create_text(left - 6, h - bottom - 2, text=short_power(lo), anchor="e", fill=GREY, font=("TkDefaultFont", 8))
        c.create_text(w - right, h - 2, text=f"last {TRACE_SECONDS:.0f} s", anchor="se", fill="#b0b5bb", font=("TkDefaultFont", 7))
        c.create_line(*coords, fill=BLUE, width=2)

    # --------------------------------------------------------- connections --
    def on_motors_button(self) -> None:
        if self.axes is not None:
            for ax in self.axes.values():
                ax.close()
            self.axes = None
            if self.opt_memory is not None:
                self.opt_memory.clear()              # positions are only valid for this connection
                self._show_memory()
            self.log("Motors disconnected.")
            self.pos_x.set("X   ---.-- µm")
            self.pos_y.set("Y   ---.-- µm")
            self.pos_x_note.set("")
            self.pos_y_note.set("")
            self.update_buttons()
            return
        try:
            speed, accel = self._motion_values()
        except ValueError as e:
            return self._fail(e)

        def work():
            axes = hw.make_axes(self.sim)
            opened = []
            try:
                for ax in axes.values():
                    ax.speed_mm_s, ax.accel_mm_s2 = speed, accel     # applied while opening
                    ax.open(self.log)
                    opened.append(ax)
                    p = ax.position_um()
                    if ax.homed:
                        self.log(f"Motor {ax.name} (S/N {ax.serial}) connected; the controller is HOMED, so "
                                 f"{p:.2f} µm is its absolute position (0 = the home end; "
                                 f"{hw.TRAVEL_UM - p:,.0f} µm of travel forward)")
                    else:
                        self.log(f"Motor {ax.name} (S/N {ax.serial}) connected, NOT homed; counter re-labelled to "
                                 f"{p:.2f} µm (no motion; free to move until the actuator's limit switch, at "
                                 f"least {hw.REFERENCE_UM / 1000:g} mm room each way before any controller "
                                 "software limit). Home motors on the Stage tab makes positions absolute.")
            except Exception:
                for ax in opened:
                    ax.close()
                raise
            self._push_positions(axes)
            return axes

        def done(axes, exc):
            if exc is None:
                self.axes = axes
                if self.opt_memory is not None:
                    self.opt_memory.clear()          # the counter was re-labelled: old positions mean nothing now
                    self._show_memory()

        self.run_job("connect", work, done)

    def on_laser_button(self) -> None:
        if self.scanner is not None:
            self._stop_detector_poll()
            self.scanner.close()
            self.scanner = None
            for v in self.det_live.values():
                v.set("---")
            self.log("Laser disconnected.")
            self.update_buttons()
            return

        def work():
            sc = hw.make_scanner(self.sim)
            sc.open(self.log)
            return sc

        def done(sc, exc):
            if exc is None:
                self.scanner = sc
                self._push_detector_names()
                self._start_detector_poll(sc)

        self.run_job("connect", work, done)

    def on_meter_button(self) -> None:
        if self.meter is not None:
            self._disconnect_meter()
            self.log("Power meter disconnected.")
            self.update_buttons()
            return
        try:
            wl = self._number(self.pm_wl, "Wavelength", 400, 1700)
            avg = int(self._number(self.pm_avg, "Averaging", 1, 3000))
        except ValueError as e:
            return self._fail(e)

        def work():
            m = hw.make_power_meter(self.sim)
            m.open(self.log, wl, avg)
            self.log(f"Power meter: wavelength {wl:g} nm, averaging {avg} samples")
            return m

        def done(m, exc):
            if exc is None:
                self.meter = m
                self._meter_applied = (wl, avg)
                self.pm_info.set("Meter: " + m.summary())
                self.monitor = hw.PowerMonitor(m, self._power_cb, self._meter_error)
                self.monitor.start()

        self.run_job("connect", work, done)

    def _disconnect_meter(self) -> None:
        mon, meter = self.monitor, self.meter
        self.monitor = self.meter = None
        if mon:
            mon.stop()
        if meter:
            try:
                meter.close()
            except Exception:
                pass
        self._clear_power()

    def _meter_error(self, e: Exception) -> None:
        """The monitor gave up after repeated read errors (monitor thread)."""
        def apply():
            self.log(f"ERROR: power meter stopped responding ({e}); disconnecting it", "err")
            if self.busy is None:
                self._disconnect_meter()
                self.update_buttons()
        self.post(apply)

    def _apply_meter_settings(self, _event=None) -> None:
        try:
            wl = self._number(self.pm_wl, "Wavelength", 400, 1700)
            avg = int(self._number(self.pm_avg, "Averaging", 1, 3000))
        except ValueError as e:
            if self.meter is not None:
                self._fail(e)
            return
        if self.meter is None or (wl, avg) == self._meter_applied:
            return
        meter, self._meter_applied = self.meter, (wl, avg)

        def work():
            try:
                meter.set_wavelength_nm(wl)
                meter.set_averaging(avg)
                self.log(f"Power meter: now set to  {meter.summary()}")
            except Exception as e:                       # noqa: BLE001
                self._meter_applied = None               # let the next Enter retry
                self.log(f"ERROR: {e}", "err")
            for n in getattr(meter, "take_notes", lambda: [])():
                self.log(f"Power meter: NOTE {n}", "dim")
            self.post(lambda: self.pm_info.set("Meter: " + meter.summary()) if self.meter is meter else None)
        threading.Thread(target=work, daemon=True).start()

    def on_meter_info(self) -> None:
        """Read every setting that changes the reading back from the meter and log it."""
        meter = self.meter
        if meter is None:
            return

        def work():
            try:
                st = meter.read_state()
            except Exception as e:                       # noqa: BLE001
                self.log(f"ERROR: could not read the meter settings ({e})", "err")
                return
            for n in getattr(meter, "take_notes", lambda: [])():
                self.log(f"Power meter: NOTE {n}", "dim")
            self.log("Power meter settings: " + ", ".join(f"{k}={v}" for k, v in st.items()))
            self.post(lambda: self.pm_info.set("Meter: " + meter.summary()) if self.meter is meter else None)
        threading.Thread(target=work, daemon=True).start()

    # --------------------------------------------------------- bias supply --
    def on_supply_button(self) -> None:
        if self.supply is not None:
            self._disconnect_supply()
            self.log("Bias supply disconnected (its outputs were left as they are).")
            self.update_buttons()
            return

        def work():
            sup = hw.make_supply(self.sim)
            sup.open(self.log)
            return sup

        def done(sup, exc):
            if exc is None:
                self.supply = sup
                f = [x.strip() for x in sup.idn.split(",")]
                extra = (f"  S/N {f[2]}" if len(f) > 2 else "") + (f"  firmware {f[3]}" if len(f) > 3 else "")
                self.bias_title.set(f"{sup.model}{extra}")
                self._bias_title_base = self.bias_title.get()
                self.supply_trouble = None
                self.supply_mon = hw.SupplyMonitor(sup, self._supply_cb, self._supply_trouble, self._supply_recovered)
                self.supply_mon.start()
                self._show_supply(sup.last)

        self.run_job("connect", work, done)

    def _disconnect_supply(self) -> None:
        mon, sup = self.supply_mon, self.supply
        self.supply_mon = self.supply = None
        self.supply_trouble = None
        if mon:
            mon.stop()
        glitches = getattr(sup, "glitches", 0)
        if glitches:
            self.log(f"Bias supply: {glitches} link glitch(es) were recovered automatically this session")
        if sup:
            try:
                sup.close()
            except Exception:
                pass
        self.bias_title.set("DC bias supply (Siglent SPD3303C): not connected")
        self._show_supply({})

    def _supply_cb(self, r: dict) -> None:
        """Monitor thread: a fresh reading of both channels."""
        sup = self.supply
        self.post(lambda: self._show_supply(r) if self.supply is sup else None)

    def _supply_trouble(self, e: Exception, secs: float) -> None:
        """Monitor thread: the supply is not answering. The connection is KEPT and retried."""
        sup = self.supply

        def apply():
            if self.supply is not sup or sup is None:
                return
            first = self.supply_trouble is None
            self.supply_trouble = secs
            now = time.monotonic()
            if first:
                self.log(f"Bias supply: NOT ANSWERING ({e}). Staying connected and retrying automatically; "
                         "its outputs are unchanged.", "err")
                self._supply_trouble_logged = now
            elif now - self._supply_trouble_logged >= 60:
                self.log(f"Bias supply: still not answering after {secs:.0f} s (USB cable unplugged or supply "
                         "switched off?); still retrying", "err")
                self._supply_trouble_logged = now
            self.bias_title.set(getattr(self, "_bias_title_base", "") + "   -   NOT ANSWERING, retrying...")
            self.update_buttons()
        self.post(apply)

    def _supply_recovered(self, secs: float) -> None:
        sup = self.supply

        def apply():
            if self.supply is not sup or sup is None:
                return
            self.supply_trouble = None
            self.log(f"Bias supply: answering again (after {secs:.0f} s)")
            self.bias_title.set(getattr(self, "_bias_title_base", ""))
            self.update_buttons()
        self.post(apply)

    def _supply_refresh(self) -> None:
        if self.supply_mon:
            self.supply_mon.refresh()

    def _show_supply(self, r: dict) -> None:
        """Update the Bias tab from a BiasSupply.read() result ({} = not connected)."""
        sets, differ = [], []
        for ch in hw.SUPPLY_CHANNELS:
            c = r.get(ch)
            if not c:
                self.bias_meas[ch].set("---")
                self._led(self.bias_led[ch], GREY)
                continue
            on, cc = c.get("on"), c.get("cc")
            if on is None:
                state, color = "", "#d0d4d9"                 # supply does not report ON/OFF
            elif not on:
                state, color = "OFF", GREY
            elif cc:
                state, color = "CC!", AMBER
            else:
                state, color = "CV", GREEN
            self.bias_meas[ch].set(f"{c['v']:6.3f} V {c['a']:6.3f} A  {state}")
            self._led(self.bias_led[ch], color)
            if c.get("set_v") is not None:
                sets.append(f"{ch} {c['set_v']:.3f} V / {c['set_a']:.3f} A")
                try:
                    v, a = float(self.bias_v[ch].get().replace(",", ".")), float(self.bias_a[ch].get().replace(",", "."))
                    if abs(v - c["set_v"]) > hw.SUPPLY_SET_TOL or abs(a - c["set_a"]) > hw.SUPPLY_SET_TOL:
                        differ.append(ch)
                except ValueError:
                    differ.append(ch)
        text = ("Settings on the supply now:  " + ",   ".join(sets)) if sets else ""
        if differ:
            text += f"   ({' and '.join(differ)} boxes differ: Apply or ON sends them)"
        self.bias_setinfo.set(text)
        if r.get("mode") and r["mode"] != "independent":
            self.bias_setinfo.set(text + f"   Supply is in {r['mode']} mode.")

    def _update_bias_desc(self) -> None:
        ch = self.sc_bias_ch.get()
        try:
            v, a = self._bias_values(ch)
            self.sc_bias_desc.set(f"ON at {v:g} V, limit {a:g} A (set on the Bias tab), and checked")
        except (ValueError, KeyError) as e:
            self.sc_bias_desc.set(f"({e})")

    def _bias_values(self, ch: str) -> tuple[float, float]:
        v = self._number(self.bias_v[ch], f"{ch} voltage", 0.0, hw.SUPPLY_MAX_V)
        a = self._number(self.bias_a[ch], f"{ch} current limit", 0.01, hw.SUPPLY_MAX_A)
        return v, a

    def _supply_do(self, fn) -> None:
        """Run fn(supply) on a thread (Apply / ON); the buttons are locked until it is done."""
        sup = self.supply
        if sup is None or self.supply_op:
            return
        self.supply_op = True
        self.update_buttons()

        def runner():
            try:
                fn(sup)
            except Exception as e:                           # noqa: BLE001
                self.log(f"ERROR: {e}", "err")
            finally:
                self._supply_refresh()

                def fin():
                    self.supply_op = False
                    self.update_buttons()
                self.post(fin)
        threading.Thread(target=runner, daemon=True).start()

    def on_bias_apply(self, ch: str) -> None:
        try:
            v, a = self._bias_values(ch)
        except ValueError as e:
            return self._fail(e)
        self._supply_do(lambda sup: sup.apply(ch, v, a, self.log))

    def on_bias_output(self, ch: str, on: bool) -> None:
        sup = self.supply
        if sup is None:
            return
        if not on:                                           # OFF: never blocked by anything else
            def off():
                try:
                    sup.set_output(ch, False, self.log)
                except Exception as e:                       # noqa: BLE001
                    self.log(f"ERROR: {e}", "err")
                self._supply_refresh()
            threading.Thread(target=off, daemon=True).start()
            return
        try:
            v, a = self._bias_values(ch)
        except ValueError as e:
            return self._fail(e)
        self._supply_do(lambda sup: sup.output_on(ch, v, a, self.log))

    # ----------------------------------------------------------------- jog --
    @staticmethod
    def _pos_note(ax, p: float) -> str:
        if not ax.homed:
            return "not homed: relative to where it was at connect"
        return f"homed: {p - hw.HOMED_MIN_UM:,.0f} µm from the home end, {hw.TRAVEL_UM - p:,.0f} µm to the far end"

    def _push_positions(self, axes: dict) -> None:
        """Read the encoders (call from the job thread that owns the motors) and show them."""
        try:
            x, y = axes["X"].position_um(), axes["Y"].position_um()
        except Exception:
            return
        nx, ny = self._pos_note(axes["X"], x), self._pos_note(axes["Y"], y)
        self.post(lambda: (self.pos_x.set(f"X {x:10.2f} µm"), self.pos_y.set(f"Y {y:10.2f} µm"),
                           self.pos_x_note.set(nx), self.pos_y_note.set(ny)))

    def on_home(self) -> None:
        """Home both axes at the same time (each on its own thread, so each K-Cube is only talked to by one)."""
        if self.axes is None or self.busy:
            return
        axes = self.axes
        again = all(ax.homed for ax in axes.values())
        msg = ("Homing drives X and Y backwards, both at once, until each actuator reaches its reverse limit "
               "switch (up to the whole 25 mm of travel), then makes that end 0, then moves both to "
               f"{hw.HOME_THEN_GO_TO_UM:,.0f} µm, the middle of the travel. From then on positions are "
               "absolute and moves past either end are refused.\n\n"
               "Nothing on the stage may hit anything on the way: home before the sample goes on, with the "
               "fibre raised clear.\n\n"
               + ("X and Y are already homed; homing again re-checks the zero.\n\n" if again else "")
               + "Home both motors now? (Stop motion stops it.)")
        if not messagebox.askokcancel("Home motors", msg, icon="warning", parent=self.root):
            self.log("Homing cancelled (nothing moved).")
            return
        try:
            speed, accel = self._motion_values()
        except ValueError as e:
            return self._fail(e)

        def work():
            failed = threading.Event()
            stop = hw.AnyEvent(self.abort, failed)
            errors: dict = {}
            shown = {n: ax.position_um() for n, ax in axes.items()}
            last = [0.0]

            def show(name, p):
                shown[name] = p
                now = time.monotonic()
                if now - last[0] > 0.2:                      # at most 5 readout updates a second
                    last[0] = now
                    x, y = shown["X"], shown["Y"]
                    self.post(lambda: (self.pos_x.set(f"X {x:10.2f} µm"), self.pos_y.set(f"Y {y:10.2f} µm"),
                                       self.pos_x_note.set("homing ..."), self.pos_y_note.set("homing ...")))

            def one(ax):
                try:
                    ax.set_motion(speed, accel)
                    ax.home(stop, self.log, on_position=lambda p, n=ax.name: show(n, p))
                except Exception as e:                       # noqa: BLE001
                    errors[ax.name] = e
                    failed.set()                             # stop the other axis too
            threads = [threading.Thread(target=one, args=(ax,), daemon=True) for ax in axes.values()]
            for t in threads:
                t.start()
            for t in threads:
                t.join()
            self._push_positions(axes)
            if errors:
                real = [e for e in errors.values() if not isinstance(e, hw.Aborted)]
                first = real[0] if real else next(iter(errors.values()))
                for e in errors.values():
                    if e is not first:
                        self.log(str(e))
                for n, ax in axes.items():
                    if ax.homed:
                        self.log(f"Motor {n}: homed (the other axis was not)")
                raise first
            self.log("Motors homed: positions are now absolute (0 = the home end of each actuator). They stay "
                     "homed until the K-Cubes lose power, also across Disconnect / Connect and GUI restarts.")
            # then both to the middle of the travel, at the Stage tab's speed
            centre = hw.HOME_THEN_GO_TO_UM
            self.log(f"Moving X and Y to {centre:,.0f} µm (middle of the travel) ...")
            self.post(lambda: (self.pos_x_note.set("moving to the middle ..."), self.pos_y_note.set("moving to the middle ...")))

            def go(ax):
                try:
                    ax.move_to_um(centre, stop)
                except Exception as e:                       # noqa: BLE001
                    errors[ax.name] = e
                    failed.set()
            threads = [threading.Thread(target=go, args=(ax,), daemon=True) for ax in axes.values()]
            for t in threads:
                t.start()
            for t in threads:
                t.join()
            self._push_positions(axes)
            if errors:
                real = [e for e in errors.values() if not isinstance(e, hw.Aborted)]
                first = real[0] if real else next(iter(errors.values()))
                for e in errors.values():
                    if e is not first:
                        self.log(str(e))
                raise first
            self.log("At the middle of the travel: X {:.2f} µm, Y {:.2f} µm (still homed)".format(
                axes["X"].position_um(), axes["Y"].position_um()))

        def done(_res, _exc):
            if self.opt_memory is not None:
                self.opt_memory.clear()              # the counters changed: remembered positions mean nothing now
                self._show_memory()

        self.run_job("home", work, done)

    def on_jog(self, axis: str, direction: int) -> None:
        if self.axes is None or self.busy:
            return
        try:
            step = self._number(self.step_var, "Step size", 0.01, hw.MAX_STEP_UM)
            speed, accel = self._motion_values()
        except ValueError as e:
            return self._fail(e)
        invert = (self.inv_x if axis == "X" else self.inv_y).get()
        delta = step * direction * (-1 if invert else 1)
        axes = self.axes
        ax = axes[axis]

        def work():
            ax.set_motion(speed, accel)
            before = ax.position_um()
            try:
                after = ax.move_by_um(delta, self.abort)
            finally:
                self._push_positions(axes)
            self.log(f"{axis} {delta:+.2f} µm: {before:.2f} -> {after:.2f} µm", "dim")

        self.run_job("move", work)

    def on_stop(self) -> None:
        self.abort.set()

    # ------------------------------------------------------------ optimize --
    def on_optimize(self) -> None:
        if self.axes is None or self.monitor is None or self.busy:
            return
        try:
            cfg = self._opt_config()
            speed, accel = self._motion_values()
        except ValueError as e:
            return self._fail(e)
        axes, monitor, memory = self.axes, self.monitor, self.opt_memory
        self.opt_state.set("Starting...")

        def work():
            for ax in axes.values():
                ax.set_motion(speed, accel)
            io = ln_row.optimizer_io(axes, monitor.read_now, self.log, self._opt_report, self.abort,
                                     after_move=lambda: self._push_positions(axes), memory=memory)
            monitor.pause()                       # the optimizer's own readings feed the display meanwhile
            try:
                return opt.ScanFitOptimizer(cfg, io).run()
            finally:
                monitor.resume()
                self._push_positions(axes)

        def done(res, exc):
            if exc is None:
                note = getattr(res, "note", "")
                self.opt_state.set(("Done: " if res.converged else "Stopped: ") + res.reason + (". Ended " + note if note else ""))
                self._adopt_lash(res, cfg)
            elif isinstance(exc, hw.Aborted):
                self.opt_state.set("Stopped by user")
            else:
                self.opt_state.set(f"Failed: {exc}")
            self._show_memory()

        self.run_job("optimize", work, done)

    def _adopt_lash(self, res, cfg) -> None:
        """If a run had to raise the backlash allowance, use that value from now on."""
        if getattr(res, "lash_um", None) is not None and res.lash_um > cfg.lash_um + 1e-9:
            try:
                current = float(self.opt_lash.get())
            except ValueError:
                current = cfg.lash_um
            if res.lash_um > current + 1e-9:
                self.opt_lash.set(f"{res.lash_um:g}")
                self.log(f"Backlash allowance on the Optimize tab set to {res.lash_um:g} µm (the stage needed more "
                         f"than {cfg.lash_um:g} µm to come back to the same spot)", "warn")

    def _show_memory(self) -> None:
        """Refresh the 'Remembered positions' box (Tk thread)."""
        mem = self.opt_memory
        if mem is None:
            return
        best = mem.best()
        if best is None:
            self.opt_best.set("Nothing remembered yet (every spot an Optimize run measures is kept until the motors "
                              "are connected again or you press Forget)")
        else:
            age = opt.fmt_age(time.monotonic() - best.t)
            self.opt_best.set(f"Best: {short_power(best.p)} at X {best.x:.2f}, Y {best.y:.2f} µm "
                              f"(measured {age} ago, {best.kind}); {len(mem)} spots remembered")
        self.opt_runs.delete(*self.opt_runs.get_children())
        for r in reversed(mem.runs[-50:]):
            self.opt_runs.insert("", "end", values=(
                r["run"], datetime.fromtimestamp(r["wall"]).strftime("%H:%M:%S"), f"{r['x']:.2f}", f"{r['y']:.2f}",
                short_power(r["power_w"]), short_power(r["best_w"]), r["note"]),
                tags=("warn",) if r["note"].startswith("WARNING") else ())
        self.update_buttons()

    def on_goto_best(self) -> None:
        if self.axes is None or self.monitor is None or self.busy or self.opt_memory is None:
            return
        best = self.opt_memory.best()
        if best is None:
            return
        try:
            cfg = self._opt_config()
            speed, accel = self._motion_values()
        except ValueError as e:
            return self._fail(e)
        axes, monitor, memory = self.axes, self.monitor, self.opt_memory
        dist = max(abs(axes["X"].position_um() - best.x), abs(axes["Y"].position_um() - best.y))
        if dist > 50 and not messagebox.askyesno(
                "Go to best", f"The best remembered spot is {dist:.0f} µm away (on another sample?).\n\nGo there anyway?",
                parent=self.root):
            return
        cfg.box_um = max(cfg.box_um, dist + 2 * cfg.max_lash_um + 10)
        self.opt_state.set("Going back to the best remembered spot...")

        def work():
            for ax in axes.values():
                ax.set_motion(speed, accel)
            io = opt.axes_io(axes, monitor.read_now, self.log, self._opt_report, self.abort,
                             after_move=lambda: self._push_positions(axes), memory=memory)
            monitor.pause()
            try:
                p = opt.ScanFitOptimizer(cfg, io).go_to(best.x, best.y)
            finally:
                monitor.resume()
                self._push_positions(axes)
            self.log(f"Went back to the best remembered spot (X {best.x:.2f}, Y {best.y:.2f} µm): {short_power(p)} now, "
                     f"{short_power(best.p)} when it was measured")
            return p

        def done(p, exc):
            if exc is None:
                self.opt_state.set(f"At the best remembered spot: {short_power(p)} now (was {short_power(best.p)})")
            elif isinstance(exc, hw.Aborted):
                self.opt_state.set("Stopped by user")
            else:
                self.opt_state.set(f"Failed: {exc}")
            self._show_memory()

        self.run_job("optimize", work, done)

    def on_forget_positions(self) -> None:
        if self.opt_memory is None:
            return
        self.opt_memory.clear()
        self.log("Optimizer: remembered positions forgotten")
        self._show_memory()

    def _opt_config(self) -> opt.OptimizerConfig:
        """The Optimize tab's settings (raises ValueError with a readable message)."""
        cfg = opt.OptimizerConfig(
            half_width_um=self._number(self.opt_half, "Scan half-width", 2.0, 25.0),
            spacing_um=self._number(self.opt_spacing, "Point spacing", 0.1, 5.0),
            readings=int(self._number(self.opt_readings, "Readings per point", 1, 50)),
            max_move_um=self._number(self.opt_maxmove, "Largest single move", 0.1, 20.0),
            settle_s=self._number(self.opt_settle, "Settle time", 0.0, 5.0),
            lash_um=self._number(self.opt_lash, "Backlash allowance", 0.0, 24.0))
        if ln_row.NEW_OPTIMIZER:
            cfg.accept_frac = self._number(self.opt_accept, "End within", 0.5, 50.0) / 100.0
        cfg.refine_half_width_um = max(min(3.0, cfg.half_width_um), 2 * cfg.spacing_um)
        cfg.check()
        return cfg

    def _opt_report(self, d: dict) -> None:
        def apply():
            self.opt_state.set(f"Running: {d['note']}" if d["note"] != "done" else "Finishing...")
            self.opt_power.set(f"Power now / best:  {short_power(d['power_w'])} / {short_power(d['best_w'])}  (medians)")
            self.opt_iter.set(f"Round / spacing:  {d['iteration']} / {d['step_um']:g} µm")
            self.opt_moved.set(f"Moved from start:  {d['dx_um']:+.2f}, {d['dy_um']:+.2f} µm"
                               + (f"   (backlash allowance {d['lash_um']:g} µm)" if "lash_um" in d else ""))
        self.post(apply)

    # ----------------------------------------------------------------- row --
    def on_row(self) -> None:
        if self.busy or None in (self.axes, self.monitor, self.scanner, self.supply):
            return
        try:
            names = self._row_names()
            step = self._number(self.row_step, "Distance between samples", 1.0, 5000.0)
            axis, sign = ROW_DIRECTIONS[self.row_dir.get()]
            if (self.inv_x if axis == "X" else self.inv_y).get():
                sign = -sign
            ch = self.row_bias_ch.get()
            limit = self._bias_values(ch)[1]
            begin = self._number(self.sc_begin, "Scan start", hw.CTL_MIN_NM, hw.CTL_MAX_NM)
            end = self._number(self.sc_end, "Scan end", hw.CTL_MIN_NM, hw.CTL_MAX_NM)
            speed_nm = self._number(self.sc_speed, "Scan speed", 0.001, 1000)
            if end <= begin:
                raise ValueError("Scan end must be larger than scan start (Laser scan tab)")
            if not self.save_dir.get().strip():
                raise ValueError("Choose a folder to save the scans in (Laser scan tab)")
            cfg = ln_row.RowConfig(
                names=names, step_um=step, axis=axis, sign=sign, save_dir=Path(self.save_dir.get().strip()),
                scan_begin_nm=begin, scan_end_nm=end, scan_speed_nm_s=speed_nm,
                damaged_below_w=self._number(self.row_damaged, "Damaged below", 1.0, 1e6) * 1e-9,
                bias_channel=ch, bias_limit_a=limit,
                bias_from_v=self._number(self.row_vfrom, "Bias from", 0.0, hw.SUPPLY_MAX_V),
                bias_to_v=self._number(self.row_vto, "Bias to", 0.0, hw.SUPPLY_MAX_V),
                bias_step_v=self._number(self.row_vstep, "Bias step", 0.01, 1.0),
                bias_settle_s=self._number(self.row_settle, "Bias wait", 0.0, 60.0),
                skip_if_out_of_range=self.row_skip.get(), bias_target=self.row_target.get(),
                save_detectors=hw.SAVE_DETECTORS[self.sc_save_dets.get()], overlap_save=self.row_overlap.get())
            if cfg.by_voltage:
                cfg.target_detector = int(self.row_det.get())
                cfg.target_lo_v = self._number(self.row_lo_v, "Target voltage (low)", 0.0, 100.0)
                cfg.target_hi_v = self._number(self.row_hi_v, "Target voltage (high)", 0.0, 100.0)
            else:
                cfg.target_lo_w = self._number(self.row_lo, "Target power (low)", 0.001, 1e4) * 1e-6
                cfg.target_hi_w = self._number(self.row_hi, "Target power (high)", 0.001, 1e4) * 1e-6
            cfg.check()
            ocfg = self._opt_config()
            speed, accel = self._motion_values()
        except ValueError as e:
            return self._fail(e)
        existing = [n for n in names if (cfg.save_dir / f"{n}.csv").exists()]
        if existing and not messagebox.askyesno(
                "Files already exist", f"{', '.join(n + '.csv' for n in existing)} already exist in that folder.\n\n"
                                       "Overwrite them when those samples are scanned?", parent=self.root):
            self.log("Row not started: some scan files already exist (change the first sample name or the folder).")
            return
        axes, monitor, supply, scanner = self.axes, self.monitor, self.supply, self.scanner
        self.row_tree.delete(*self.row_tree.get_children())
        for i, n in enumerate(names):
            self.row_tree.insert("", "end", iid=str(i), values=(n, "waiting", "", "", "", "", ""))
        self.row_progress["value"] = 0.0
        self.row_status.set(f"Starting: {len(names)} samples, {names[0]} -> {names[-1]}")
        self.tabs.select(self.row_tab)
        self.qtab.prepare_row(names)
        self.dettab.prepare_row(names)

        def status(i: int, frac: float, text: str) -> None:
            def apply():
                self.row_status.set(f"Sample {i + 1}/{len(names)}   {text}")
                self.row_progress["value"] = (i + min(max(frac, 0.0), 1.0)) / len(names)
            self.post(apply)

        def on_result(r: ln_row.SampleResult) -> None:
            bad = r.status in ("damaged", "not optimized", "error", "stopped") or r.status.startswith("not scanned")
            tag = ("bad" if bad else "warn" if (r.note and r.scanned) else
                   "run" if r.status == "running" or r.status.startswith("saving") else "")
            def target(w, v):
                return f"{v:.3f} V" if v is not None else short_power(w) if w is not None else ""
            vals = (r.name, r.status, short_power(r.opt_w) if r.opt_w is not None else "",
                    f"{r.bias_v:.2f} V" if r.bias_v is not None else "",
                    target(r.biased_w, r.biased_det_v), target(r.after_w, r.after_det_v),
                    r.file + (f"  ({r.note})" if r.note and r.file else "") if r.file else r.note)
            self.post(lambda: self.row_tree.item(str(r.index), values=vals, tags=(tag,)) if self.row_tree.exists(str(r.index)) else None)
            if bad:
                self.qtab.mark(r.name, f"{r.status}: not scanned" + (f" ({r.note})" if r.note else ""))
                self.dettab.mark(r.name, f"{r.status}: not scanned" + (f" ({r.note})" if r.note else ""))

        def work():
            for ax in axes.values():
                ax.set_motion(speed, accel)
            if cfg.by_voltage:                            # check the detector can be read before anything moves
                v0 = scanner.read_detector_v(cfg.target_detector)
                self.log(f"Row: biasing to detector {cfg.target_detector} at {cfg.target_lo_v:.3f}-"
                         f"{cfg.target_hi_v:.3f} V (it reads {v0:.3f} V now, bias as it is)")
            io = ln_row.RowIO(axes=axes, supply=supply, scanner=scanner, read_power=monitor.read_now,
                              read_detector=scanner.read_detector_v,
                              pause_monitor=monitor.pause, resume_monitor=monitor.resume,
                              make_opt_config=lambda: copy.copy(ocfg), log=self.log, status=status,
                              on_result=on_result, push_positions=lambda: self._push_positions(axes),
                              abort=self.abort, opt_report=self._opt_report,
                              on_scan_saved=lambda r, path, res: (self.qtab.scan_saved(r.name, path),
                                                                  self.dettab.scan_saved(r.name, path, res),
                                                                  self._plot_scan(res, r.name)),
                              on_optimized=lambda r, res: self.post(lambda: self._adopt_lash(res, ocfg)))
            runner = ln_row.RowRunner(cfg, io)
            self._row_runner = runner
            runner.run()
            return runner

        def done(runner, exc):
            r = getattr(self, "_row_runner", None)
            counts = ", ".join(f"{v} {k}" for k, v in r.counts().items() if k != "waiting") if r else ""
            if exc is None:
                self.row_progress["value"] = 1.0
                self.row_status.set(f"Row done: {counts}")
            elif isinstance(exc, hw.Aborted):
                self.row_status.set(f"Row stopped by user ({counts}); bias set back to 0 V; scans already "
                                    f"recorded were saved")
            else:
                self.row_status.set(f"Row stopped by an error ({counts}): {exc}")

        self.run_job("row", work, done)

    # ---------------------------------------------------------------- scan --
    def on_browse(self) -> None:
        d = filedialog.askdirectory(initialdir=self.save_dir.get() or str(HERE), title="Folder for scan files")
        if d:
            self.save_dir.set(d)

    # ----------------------------------------------------------- detectors --
    def _push_detector_names(self) -> None:
        if self.scanner is not None:
            self.scanner.detector_names = {k: v.get() for k, v in self.det_name.items()}

    def _start_detector_poll(self, sc) -> None:
        self._stop_detector_poll()
        stop = threading.Event()
        self._det_stop = stop

        def run():
            errors = 0
            while not stop.wait(0.5):
                if self.scanner is not sc:
                    return
                try:
                    vals = sc.read_detectors()
                    errors = 0
                except Exception as e:                   # noqa: BLE001
                    errors += 1
                    if errors == 1:
                        self.log(f"Laser: could not read the detector inputs ({e}); retrying", "dim")
                    vals = "error"
                self.post(lambda v=vals: self._show_detectors(v))
        threading.Thread(target=run, daemon=True).start()

    def _stop_detector_poll(self) -> None:
        stop = getattr(self, "_det_stop", None)
        if stop is not None:
            stop.set()

    def _show_detectors(self, vals) -> None:
        if self.scanner is None:
            return
        for i, (k, *_r) in enumerate(hw.DETECTOR_INPUTS):
            if vals is None:
                self.det_live[k].set("(scanning)")
            elif vals == "error":
                self.det_live[k].set("read error")
            else:
                self.det_live[k].set(f"{vals[i]:8.4f}")

    def _plot_scan(self, res, name: str) -> None:
        """Show both detectors of a finished scan on the Laser scan tab (called from a job thread)."""
        if res is None:
            return
        self._last_scan = (res, name)                    # for the viewer (kept even without a plot)
        if self.scan_plot is None:
            self.post(lambda: self.btn_view.configure(state="normal" if ln_scanview.HAVE_MPL else "disabled"))
            return
        try:
            import numpy as np
            x = np.asarray(res.wavelength_nm, dtype=np.float64)
            turn = hw.triangle_turn(x)                   # a triangle scan: forward and back legs drawn separately
            spans = [(0, x.size)] if turn < 0 else [(0, turn + 1), (turn, x.size)]
            nb = 1200 // len(spans)
            legs = []
            for a, z in spans:
                m = ((z - a) // nb) * nb
                if m < nb:
                    continue
                env = []
                for v in (res.ch1_v, res.ch2_v):
                    if v is None:
                        env.append(None)
                        continue
                    b = np.asarray(v[a:a + m], dtype=np.float64).reshape(nb, -1)
                    env.append((b.min(axis=1), b.max(axis=1)))   # min / max per bin: narrow dips stay visible
                legs.append((x[a:a + m].reshape(nb, -1).mean(axis=1), env))
            if not legs:
                return
            headers = res.headers
        except Exception as e:                           # noqa: BLE001
            self.log(f"(could not plot the scan: {e})", "dim")
            return
        self.post(lambda: self._draw_scan_plot((name, legs, headers)))

    def _draw_scan_plot(self, data) -> None:
        fig, ax1, ax2, canvas = self.scan_plot
        cols = {1: "#1f6feb", 2: "#c0392b"}
        for k, ax in ((1, ax1), (2, ax2)):
            ax.clear()
            ax.tick_params(labelsize=7, colors=cols[k], axis="y")
            ax.tick_params(labelsize=7, axis="x")
            ax.set_ylabel(f"det. {k} (V)", fontsize=7, color=cols[k])
        ax1.grid(True, alpha=0.3)
        ax2.yaxis.set_label_position("right")
        if data is None:
            ax1.set_title("Last scan: both detectors (appears after a scan)", fontsize=8)
        else:
            name, legs, headers = data
            names = {i: v.get() for i, v in self.det_name.items()}
            parts = []
            for k, ax in ((1, ax1), (2, ax2)):
                if legs[0][1][k - 1] is None:
                    parts.append(f"detector {k} not in the file")
                    continue
                for j, (xb, env) in enumerate(legs):        # a triangle's back leg lighter
                    e = env[k - 1]
                    ax.fill_between(xb, e[0], e[1], color=cols[k], linewidth=0.6, alpha=0.85 if j == 0 else 0.35)
                parts.append(hw.detector_label(k, names) + (" (blue, left)" if k == 1 else " (red, right)"))
            if len(legs) > 1:
                parts.append("back leg lighter")
            ax1.set_title(f"Last scan {name}:  " + ";  ".join(parts), fontsize=7.5)
            self.btn_view.configure(state="normal" if ln_scanview.HAVE_MPL else "disabled")
        ax1.set_xlabel("wavelength (nm)", fontsize=7)
        canvas.draw_idle()

    # ------------------------------------------------------------ viewer --
    def _det_names(self) -> dict:
        return {k: v.get() for k, v in self.det_name.items()}

    def on_view_scan(self, quiet: bool = False) -> None:
        """Open the last scan (Laser scan tab or Row) in a separate zoomable window."""
        if not ln_scanview.HAVE_MPL:
            return
        if self._last_scan is None:
            if not quiet:
                messagebox.showinfo("Scan viewer", "No scan yet. Run a scan, or use 'Open a saved scan...'.",
                                    parent=self.root)
            return
        res, name = self._last_scan
        try:
            ln_scanview.ScanViewer(self.root, ln_scanview.ViewData.from_result(res, name), self._det_names())
        except Exception as e:                           # noqa: BLE001
            self.log(f"ERROR: could not open the scan viewer ({e})", "err")
            self.log(traceback.format_exc(), "dim")

    def on_view_file(self) -> None:
        """Open a saved scan file (TOPAS 'Export data' format) in the viewer; the file is read in the background."""
        path = filedialog.askopenfilename(parent=self.root, title="Open a saved scan",
                                          initialdir=self.save_dir.get() or str(HERE),
                                          filetypes=[("Scan files", "*.csv"), ("All files", "*.*")])
        if not path:
            return
        path = Path(path)
        self.log(f"Viewer: reading {path.name} ...")
        names = self._det_names()

        def load():
            try:
                t0 = time.monotonic()
                data = ln_scanview.ViewData.from_file(path)
                dt = time.monotonic() - t0
            except Exception as e:                       # noqa: BLE001
                msg = f"could not read {path.name} as a scan file ({e})"
                self.log(f"ERROR: viewer: {msg}", "err")
                self.post(lambda: messagebox.showerror("Scan viewer", msg[0].upper() + msg[1:], parent=self.root))
                return

            def show():
                self.log(f"Viewer: {path.name}: {data.n:,} rows read in {dt:.1f} s")
                try:
                    ln_scanview.ScanViewer(self.root, data, names)
                except Exception as e:                   # noqa: BLE001
                    self.log(f"ERROR: could not open the scan viewer ({e})", "err")
            self.post(show)
        threading.Thread(target=load, daemon=True).start()

    def on_scan(self) -> None:
        if self.scanner is None or self.busy:
            return
        try:
            name = clean_scan_name(self.sc_name.get())
            begin = self._number(self.sc_begin, "Scan start", hw.CTL_MIN_NM, hw.CTL_MAX_NM)
            end = self._number(self.sc_end, "Scan end", hw.CTL_MIN_NM, hw.CTL_MAX_NM)
            speed = self._number(self.sc_speed, "Scan speed", 0.001, 1000)
            if end <= begin:
                raise ValueError("Scan end must be larger than scan start")
            if not self.save_dir.get().strip():
                raise ValueError("Choose a folder to save the scan in")
        except ValueError as e:
            return self._fail(e)
        path = Path(self.save_dir.get().strip()) / f"{name}.csv"
        if path.exists() and not messagebox.askyesno(
                "File already exists", f"{path.name} already exists in that folder.\n\nOverwrite it?", parent=self.root):
            self.log(f"Scan not started: {path.name} already exists (change the scan name).")
            return
        bias = None
        if self.sc_bias.get():
            if self.supply is None:
                return self._fail(ValueError("Connect the bias supply first (or untick 'Bias before each scan')"))
            try:
                ch = self.sc_bias_ch.get()
                bv, ba = self._bias_values(ch)
                settle = self._number(self.sc_bias_settle, "Bias wait", 0, 600)
            except ValueError as e:
                return self._fail(e)
            bias = (self.supply, ch, bv, ba, settle, self.sc_bias_off.get())
        scanner = self.scanner
        dets = hw.SAVE_DETECTORS[self.sc_save_dets.get()]
        triangle = self._scan_shape() == "triangle"
        saved = [None]
        self.set_progress(0.0, "Starting scan...")

        def work():
            note = ""
            try:
                if bias:
                    sup, ch, bv, ba, settle, _ = bias
                    self.set_progress(0.0, f"Switching on the bias: {ch} {bv:g} V ...")
                    r = sup.ensure_bias(ch, bv, ba, settle, self.log, self.abort)
                    self._supply_refresh()
                    note = f"; bias {ch} {bv:.3f} V, measured {r['v']:.3f} V / {r['a']:.3f} A"
                res = scanner.scan(begin, end, speed, self.set_progress, self.log, self.abort, triangular=triangle)
                self.set_progress(0.92, f"Saving {res.n:,} rows...")
                hw.write_scan_csv(path, res, self.set_progress, dets)
                res = res.keeping(dets)
                saved[0] = res
                if triangle:
                    self.log(f"Triangle scan '{name}' saved: {path}  ({res.n:,} rows in acquisition order: forward "
                             f"then back, {saved_columns_text(res)}{note})")
                    self._plot_scan(res, name + " (triangle)")
                else:
                    self.log(f"Scan '{name}' saved: {path}  ({res.n:,} rows, {saved_columns_text(res)}{note})")
                    self._plot_scan(res, name)
            finally:
                if bias and bias[5]:
                    try:
                        bias[0].set_output(bias[1], False, self.log)
                    except Exception as e:                   # noqa: BLE001
                        self.log(f"ERROR: could not switch {bias[1]} off after the scan ({e})", "err")
                    self._supply_refresh()
            return path

        def done(p, exc):
            if exc is None:
                self.set_progress(1.0, f"Saved {p.name}")
                if triangle:                    # both legs in one file: the fits expect one sweep
                    self.log("Triangle CSV kept in full; automatic Q fitting and detector check skipped "
                             "(split the legs before fitting).")
                else:
                    self.qtab.scan_saved(name, p)
                    self.dettab.scan_saved(name, p, saved[0])
                if self.sc_autoinc.get():
                    self.sc_name.set(next_scan_name(name))
            else:
                self.set_progress(0.0, "Scan stopped" if isinstance(exc, hw.Aborted) else "Scan failed")

        self.run_job("scan", work, done)

    # --------------------------------------------------------------- close --
    def on_close(self) -> None:
        self.abort.set()
        self._stop_detector_poll()
        t_end = time.monotonic() + 3.0
        while self.busy and time.monotonic() < t_end:       # let a running job unwind
            self.root.update()
            time.sleep(0.02)
        if self.monitor:
            self.monitor.stop()
        if self.supply_mon:
            self.supply_mon.stop()
        for closer in ([m.close for m in (self.meter, self.scanner, self.supply) if m] +
                       [a.close for a in (self.axes or {}).values()]):
            try:
                closer()
            except Exception:
                pass
        self._save_settings()
        self.qtab.close()
        self.dettab.close()
        self.root.destroy()


def main() -> None:
    ap = argparse.ArgumentParser(description="LN characterization control panel")
    ap.add_argument("--sim", action="store_true", help="simulate motors, power meter and laser (no hardware)")
    args = ap.parse_args()
    root = tk.Tk()
    App(root, sim=args.sim)
    root.mainloop()


if __name__ == "__main__":
    main()