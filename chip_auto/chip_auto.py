"""
LN Chip Automation: scan the devices of a chip, positions taken from its GDS layout.

A separate program from the control panel (ln_gui.py); keep it in its own folder. Only one of the two can
use the instruments at a time.

Run on the lab PC (Windows, Python 3.12):
    py -3.12 chip_auto.py            # real hardware
    py -3.12 chip_auto.py --sim      # simulated motors, power meter, laser and supply (works anywhere)

Needs:  py -3.12 -m pip install pylablib toptica-lasersdk pyvisa numpy matplotlib gdstk
Files in this folder: chip_auto.py, chip_session.py, chip_map.py, chip_layoutview.py, chip_q.py, chip_theme.py,
ln_hardware.py, ln_row.py, ln_gds.py, ln_scanview.py, ring_q.py and ln_optimizer.py (your own copy, from the
control panel's folder).

Window
  * header: chip and calibration state, the instruments' status, Bias OFF and STOP (always in the same place)
  * top:    Instruments (connect / disconnect, Connect all, Home motors, Settings) and Live readings
            (power + 30 s trace, stage X / Y, detector inputs, bias supply outputs)
  * left:   the chip map (click a device to pick it; Ctrl-click to add it to the scan or remove it), "Layout
            window" (the GDS to zoom into and measure with rulers: chip_layoutview.py), the picked device
  * right:  the five steps (click a circle to open one):
              1 Chip         load the GDS, check the row names; the rows' gratings, rings and output fibres
              2 Calibrate    arrows + Optimize to put fibre 2 on a device's input grating, then "Add as calibration
                             point" (3 devices not in one row the first time, 2 afterwards; optional fibre heights)
              3 Scan setup   which devices (grouped by output cables), laser scan, bias, checks
              4 Run          checklist, Run / Stop, a line per device, the last scan (and the viewer)
              5 Q factors    every saved scan fitted (ring_q), compared across the devices; the map can be
                             coloured by Q (chip_q.py)
  * bottom: the log (also written to chip_auto.log)

Fibre array: 4 fibres 250 µm apart (1-4 from the left), fibre 2 = input. A device's position is its input
grating (2nd of 4 gratings, left of 2). Output fibres: 2 gratings -> 3; odd number of rings -> 1 + 3; even ->
3 + 4 (rings counted from the GDS). A run does the devices of one cabling first and pauses once, with the bias at
0 V, for you to move the output cables (see ln_gds.py).

Look: chip_theme.py (rounded widgets drawn with Pillow, which comes with matplotlib).

What a run does per device (ln_row.py): move (corrected by the offset the optimizer found on the nearest
device already done, never leaving the area around the selected devices), optimize, bias into the target,
laser scan, bias 0 V, then download + save the scan in the background while it moves on.
The motors only move X and Y: the fibre height is never changed by the program.
"""
from __future__ import annotations

import argparse
import collections
import copy
import json
import math
import os
import queue
import re
import sys
import threading
import time
import tkinter as tk
import traceback
from datetime import datetime
from pathlib import Path
from tkinter import filedialog, messagebox, simpledialog, ttk
from tkinter import font as tkfont

HERE = Path(__file__).resolve().parent


def _missing_modules() -> list:
    need = ["ln_hardware", "ln_optimizer", "ln_row", "ln_gds", "chip_session", "chip_map", "ln_scanview", "ring_q",
            "chip_theme", "chip_q", "chip_layoutview"]
    out = []
    for m in need:
        if not (HERE / f"{m}.py").exists():
            out.append(f"{m}.py")
    return out


_MISSING = _missing_modules()
if _MISSING:
    _r = tk.Tk()
    _r.withdraw()
    messagebox.showerror(
        "LN Chip Automation: files missing",
        "These files must be in the same folder as chip_auto.py:\n\n  " + "\n  ".join(_MISSING) +
        ("\n\nln_optimizer.py: copy your own from the control panel's folder (ln_autoalign)."
         if "ln_optimizer.py" in _MISSING else ""))
    sys.exit(1)

import ln_hardware as hw          # noqa: E402
import ln_optimizer as opt        # noqa: E402
import ln_row                     # noqa: E402
import ln_gds as g                # noqa: E402
import ln_scanview                # noqa: E402
import chip_map                   # noqa: E402
import chip_q                     # noqa: E402
import chip_layoutview            # noqa: E402
import chip_theme as T            # noqa: E402
from chip_session import ChipSession, short_status   # noqa: E402

SETTINGS_FILE = HERE / "chip_auto_settings.json"
LOG_FILE = HERE / "chip_auto.log"
PROFILE_DIR = HERE / "chip_profiles"
TRACE_SECONDS = 30.0
GOTO_CONFIRM_UM = 300.0
PREFIX_RE = re.compile(r"^[A-Za-z0-9_\-]+$")

GREY, GREEN, AMBER, RED, BLUE = T.FAINT, T.GREEN, T.AMBER, T.RED, T.ACCENT
INK = T.INK

DEFAULTS = {
    # stage / motion
    "step_um": "5", "speed_mm_s": str(hw.MOTOR_SPEED_MM_S), "accel_mm_s2": str(hw.MOTOR_ACCEL_MM_S2),
    "invert_x": False, "invert_y": False,
    # power meter
    "pm_wavelength_nm": str(hw.PM_WAVELENGTH_NM), "pm_averaging": str(hw.PM_AVERAGING),
    # optimizer
    "opt_half_width_um": "5.0", "opt_spacing_um": "1.0", "opt_readings": "5", "opt_max_move_um": "2.0",
    "opt_settle_s": "0.15", "opt_lash_um": "8.0", "opt_accept_pct": "5",
    # laser scan
    "scan_begin_nm": "1510.0", "scan_end_nm": "1630.0", "scan_speed_nm_s": "12.0",
    "save_dir": str(HERE / "scans"), "scan_save_dets": "both", "prefix": "", "det1_name": "", "det2_name": "",
    # bias
    "bias_ch": "CH1", "bias_from": "3.80", "bias_to": "4.10", "bias_step": "0.02", "bias_settle": "0.5",
    "bias_limit_a": "0.05", "bias_target": "power", "target_lo_uw": "0.5", "target_hi_uw": "1.0",
    "target_det": "1", "target_lo_v": "1.0", "target_hi_v": "2.0", "skip_oor": False,
    # run
    "damaged_nw": "100", "overlap": True, "snake": True, "margin_um": "150", "goto_then_opt": True,
    "group_cabling": True,
    # chip
    "gds": "", "layer": "auto", "z_unit": "µm", "z_up": "higher", "mirrored": "",
    # Q factors
    **chip_q.DEFAULTS, "q_map": False,
}
STEP_CHOICES = ("0.5", "1", "2", "5", "10", "25", "100", "250", "1000")
SAVE_DET_TEXT = {"both": "both detectors", "1": "detector 1 only", "2": "detector 2 only"}


# ----------------------------------------------------------------- helpers --
def format_power(w: float) -> tuple:
    a = abs(w)
    val = f"{w * 1e3:.3f} mW" if a >= 1e-3 else f"{w * 1e6:.3f} µW" if a >= 1e-6 else f"{w * 1e9:.1f} nW"
    return val, (f"{10 * math.log10(w / 1e-3):.2f} dBm" if w > 0 else "-- dBm")


def short_power(w) -> str:
    if w is None:
        return ""
    a = abs(w)
    return f"{w * 1e3:.2f} mW" if a >= 1e-3 else f"{w * 1e6:.2f} µW" if a >= 1e-6 else f"{w * 1e9:.0f} nW"


def arrow_icon(direction: str, color: str, size: int = 20) -> tk.PhotoImage:
    img = tk.PhotoImage(width=size, height=size)
    mid = size / 2
    for i in range(size):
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


def set_opts(widget, **kw) -> None:
    """widget.configure(**kw), but only the options that change: Tk redraws a widget on every configure, and
    update_ui runs on most actions (about 45 ms of redraws per call when it re-applied every button)."""
    new = {}
    for k, v in kw.items():
        try:
            if str(widget.cget(k)) == str(v):
                continue
        except tk.TclError:
            pass
        new[k] = v
    if new:
        widget.configure(**new)


def ordinal(n: int) -> str:
    return f"{n}{'th' if 10 <= n % 100 <= 20 else {1: 'st', 2: 'nd', 3: 'rd'}.get(n % 10, 'th')}"


class App:
    def __init__(self, root: tk.Tk, sim: bool):
        self.root, self.sim = root, sim
        self.axes = None
        self.meter = self.monitor = None
        self.scanner = None
        self.supply = self.supply_mon = None
        self.supply_trouble = None
        self.busy = None                       # None | connect | move | home | optimize | read | row
        self.abort = threading.Event()
        self.q: queue.Queue = queue.Queue()
        self.settings = {**DEFAULTS, **self._load_settings()}
        self.trace: collections.deque = collections.deque()
        self._recent: collections.deque = collections.deque(maxlen=5)
        self.max_w = None
        self.last_pos = None
        self.opt_memory = opt.PositionMemory() if ln_row.NEW_OPTIMIZER else None
        self.session = ChipSession({"yes": True, "no": False}.get(self.settings["mirrored"]))
        self.motors_homed = None
        self.run_area = None
        self.run_map: dict = {}                # scan name -> device name, during a run
        self.run_info = None                   # (start time, n) of the run in progress
        self.last_scan = None                  # (ScanResult, name) for the viewer
        self.cables_on = None                  # output fibres the cables are on during a run
        self._loading = False
        self._map_pending = False
        self._det_stop = None
        self.v: dict = {}

        root.title("LN Chip Automation" + ("  -  SIMULATION" if sim else ""))
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        root.geometry(f"{min(1600, max(1300, sw - 40))}x{min(1040, max(880, sh - 90))}+10+10")
        root.minsize(1300, 860)
        self._build()
        self.update_ui()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.after(50, self._pump)
        root.after(100, self._animate)
        self.log("Ready." + (" SIMULATION: no hardware is touched." if sim else
                             " Connect the instruments (Connect all), then follow steps 1 to 4 on the right."))
        if self.settings["gds"]:
            root.after(300, lambda: self.load_gds(Path(self.settings["gds"]), quiet=True))

    # ============================================================ settings ==
    @staticmethod
    def _load_settings() -> dict:
        try:
            return json.loads(SETTINGS_FILE.read_text(encoding="utf-8"))
        except Exception:
            return {}

    def _save_settings(self) -> None:
        try:
            for k, var in self.v.items():
                self.settings[k] = var.get()
            self.settings["mirrored"] = "" if self.session.mirrored is None else ("yes" if self.session.mirrored else "no")
            SETTINGS_FILE.write_text(json.dumps(self.settings, indent=2), encoding="utf-8")
        except Exception:
            pass

    def var(self, key: str):
        """The Tk variable of a setting (created on first use, starting from the saved value)."""
        if key not in self.v:
            val = self.settings.get(key, DEFAULTS.get(key, ""))
            self.v[key] = tk.BooleanVar(value=bool(val)) if isinstance(DEFAULTS.get(key), bool) else tk.StringVar(value=str(val))
        return self.v[key]

    def num(self, key: str, what: str, lo: float, hi: float) -> float:
        text = str(self.var(key).get()).replace(",", ".").strip()
        try:
            x = float(text)
        except ValueError:
            raise ValueError(f"{what}: '{text}' is not a number") from None
        if not lo <= x <= hi:
            raise ValueError(f"{what} must be between {lo:g} and {hi:g}")
        return x

    # ================================================================== UI ==
    def _build(self) -> None:
        root = self.root
        self.themed = T.apply(root)
        self.fam = T.FONTS["base"][0]
        self.bg = T.SURFACE
        root.columnconfigure(0, weight=1)
        root.rowconfigure(1, weight=1)
        self.header = T.Header(root, "LN Chip Automation")
        self.header.grid(row=0, column=0, sticky="ew")

        outer = ttk.Frame(root, padding=(14, 12, 14, 12), style="App.TFrame")
        outer.grid(row=1, column=0, sticky="nsew")
        outer.columnconfigure(0, weight=1)
        outer.rowconfigure(1, weight=1)

        top = ttk.Frame(outer, style="App.TFrame")
        top.grid(row=0, column=0, sticky="ew")
        top.columnconfigure(1, weight=1)
        self._build_instruments(top)
        self._build_live(top)

        main = ttk.Frame(outer, style="App.TFrame")
        main.grid(row=1, column=0, sticky="nsew", pady=(12, 0))
        main.columnconfigure(0, weight=1)
        main.rowconfigure(0, weight=1)
        self._build_map(main)
        right = ttk.Frame(main, style="App.TFrame")
        right.grid(row=0, column=1, sticky="nsew", padx=(12, 0))
        right.columnconfigure(0, weight=1)
        right.rowconfigure(1, weight=1)
        self.stepper = T.Stepper(right, ["Chip", "Calibrate", "Scan setup", "Run", "Q factors"],
                                 lambda i: self.steps.select(i))
        self.stepper.grid(row=0, column=0, sticky="ew", pady=(0, 2))
        self.steps = ttk.Notebook(right, style="Step.TNotebook")
        self.steps.grid(row=1, column=0, sticky="nsew")
        self.page_chip = self._page(self._build_chip_page)
        self.page_cal = self._page(self._build_cal_page)
        self.page_setup = self._page(self._build_setup_page)
        self.page_run = self._page(self._build_run_page)
        self.page_q = self._page(self._build_q_page)
        self.steps.bind("<<NotebookTabChanged>>", lambda e: self._show_steps())

        lg = ttk.Frame(outer, style="Card.TFrame", padding=(16, 10, 16, 12))
        lg.grid(row=2, column=0, sticky="ew", pady=(12, 0))
        lg.columnconfigure(1, weight=1)
        ttk.Label(lg, text="Log", style="CardHead.TLabel").grid(row=0, column=0, sticky="nw", padx=(0, 14))
        self.text = tk.Text(lg, height=3, wrap="word", state="disabled", font=T.FONTS["mono_small"], relief="flat",
                            background=T.SURFACE, foreground=T.INK, borderwidth=0, highlightthickness=0, padx=2)
        sb = ttk.Scrollbar(lg, command=self.text.yview)
        self.text.configure(yscrollcommand=sb.set)
        self.text.grid(row=0, column=1, sticky="ew")
        sb.grid(row=0, column=2, sticky="ns")
        for tag, col in (("err", T.RED), ("dim", T.FAINT), ("warn", T.AMBER), ("ok", T.GREEN)):
            self.text.tag_configure(tag, foreground=col)

    def _page(self, builder) -> ttk.Frame:
        """One step's page: scrolls when its content is taller than the window leaves room for."""
        sp = T.ScrollPage(self.steps)
        sp.inner.columnconfigure(0, weight=1)
        self.steps.add(sp, text="")
        builder(sp.inner)
        return sp

    def _led(self, parent) -> tk.Canvas:
        return T.dot(parent, 11, T.SURFACE)

    @staticmethod
    def _set_led(c: tk.Canvas, color: str) -> None:
        c.itemconfigure("led", fill=color)

    def _card(self, parent, title: str = "", padding=(18, 12, 18, 14), **grid) -> ttk.Frame:
        """A white rounded card (with a title line if given); grid keywords place it."""
        f = ttk.Frame(parent, style="Card.TFrame", padding=padding)
        f.grid(**grid)
        if title:
            ttk.Label(f, text=title, style="CardHead.TLabel").grid(row=0, column=0, columnspan=20, sticky="w",
                                                                   pady=(0, 6))
        return f

    def _vsep(self, parent, col: int) -> None:
        ttk.Separator(parent, orient="vertical").grid(row=0, column=col, rowspan=4, sticky="ns", padx=14, pady=4)

    # ---------------------------------------------------------------- top --
    def _build_instruments(self, top) -> None:
        f = self._card(top, "", padding=(18, 12, 18, 14), row=0, column=0, sticky="nsw")
        self.conn = {}
        items = (("motors", "Motors X / Y", self.toggle_motors), ("meter", "Power meter", self.toggle_meter),
                 ("laser", "Laser", self.toggle_laser), ("supply", "Bias supply", self.toggle_supply))
        for k, (key, label, cmd) in enumerate(items):
            r, c = divmod(k, 2)
            led = self._led(f)
            led.grid(row=1 + r, column=3 * c, padx=(0 if c == 0 else 18, 6), pady=3)
            ttk.Label(f, text=label, width=11).grid(row=1 + r, column=3 * c + 1, sticky="w")
            b = ttk.Button(f, text="Connect", width=10, command=cmd)
            b.grid(row=1 + r, column=3 * c + 2, pady=3)
            self.conn[key] = (led, b)
        bar = ttk.Frame(f)
        bar.grid(row=3, column=0, columnspan=6, sticky="w", pady=(8, 0))
        self.btn_all = ttk.Button(bar, text="Connect all", style="Accent.TButton", command=self.connect_all)
        self.btn_all.grid(row=0, column=0)
        self.btn_home = ttk.Button(bar, text="Home motors...", command=self.on_home)
        self.btn_home.grid(row=0, column=1, padx=6)
        self.btn_settings = ttk.Button(bar, text="Settings...", command=self.open_settings)
        self.btn_settings.grid(row=0, column=2)

    def _build_live(self, top) -> None:
        f = self._card(top, "", padding=(20, 12, 18, 14), row=0, column=1, sticky="nsew", padx=(12, 0))
        f.columnconfigure(1, weight=1)
        pw = ttk.Frame(f)
        pw.grid(row=0, column=0, sticky="nw")
        ttk.Label(pw, text="OPTICAL POWER", style="CardMono.TLabel").grid(row=0, column=0, sticky="w")
        self.pw_big = tk.StringVar(value="---")
        self.pw_small = tk.StringVar(value="power meter not connected")
        ttk.Label(pw, textvariable=self.pw_big, style="Big.TLabel", width=9).grid(row=1, column=0, sticky="w")
        ttk.Label(pw, textvariable=self.pw_small, style="Hint.TLabel").grid(row=2, column=0, sticky="w")
        mr = ttk.Frame(pw)
        mr.grid(row=3, column=0, sticky="w", pady=(4, 0))
        self.pw_max = tk.StringVar(value="max ---")
        ttk.Label(mr, textvariable=self.pw_max, style="Hint.TLabel").grid(row=0, column=0)
        ttk.Button(mr, text="Reset", width=6, command=self._reset_max).grid(row=0, column=1, padx=(8, 0))
        self.trace_c = tk.Canvas(f, height=86, width=200, background=T.SURFACE, highlightthickness=0, bd=0)
        self.trace_c.grid(row=0, column=1, sticky="nsew", padx=(14, 0), pady=2)
        self.trace_c.bind("<Configure>", lambda e: self._draw_trace())
        self._vsep(f, 2)

        sp = ttk.Frame(f)
        sp.grid(row=0, column=3, sticky="nw")
        ttk.Label(sp, text="STAGE", style="CardMono.TLabel").grid(row=0, column=0, sticky="w")
        self.pos_x = tk.StringVar(value="X        ---")
        self.pos_y = tk.StringVar(value="Y        ---")
        self.pos_note = tk.StringVar(value="motors not connected")
        ttk.Label(sp, textvariable=self.pos_x, style="Pos.TLabel").grid(row=1, column=0, sticky="w", pady=(4, 0))
        ttk.Label(sp, textvariable=self.pos_y, style="Pos.TLabel").grid(row=2, column=0, sticky="w")
        ttk.Label(sp, textvariable=self.pos_note, style="Hint.TLabel").grid(row=3, column=0, sticky="w", pady=(2, 0))
        self._vsep(f, 4)

        dt = ttk.Frame(f)
        dt.grid(row=0, column=5, sticky="nw")
        ttk.Label(dt, text="DETECTORS", style="CardMono.TLabel").grid(row=0, column=0, columnspan=2, sticky="w")
        self.det_live = {}
        for k in (1, 2):
            self.det_live[k] = tk.StringVar(value="---")
            ttk.Label(dt, text=f"{k}", style="Hint.TLabel").grid(row=k, column=0, sticky="w", pady=(4 if k == 1 else 0, 0))
            ttk.Label(dt, textvariable=self.det_live[k], style="Pos.TLabel", width=10).grid(
                row=k, column=1, sticky="w", padx=(6, 0), pady=(4 if k == 1 else 0, 0))
        self._vsep(f, 6)

        bs = ttk.Frame(f)
        bs.grid(row=0, column=7, sticky="nw")
        ttk.Label(bs, text="BIAS SUPPLY", style="CardMono.TLabel").grid(row=0, column=0, sticky="w")
        self.bias_live = {ch: tk.StringVar(value=f"{ch}  ---") for ch in hw.SUPPLY_CHANNELS}
        for i, ch in enumerate(hw.SUPPLY_CHANNELS):
            ttk.Label(bs, textvariable=self.bias_live[ch], style="Pos.TLabel").grid(
                row=1 + i, column=0, sticky="w", pady=(4 if i == 0 else 0, 0))
        self.bias_note = tk.StringVar(value="")
        ttk.Label(bs, textvariable=self.bias_note, style="Warn.TLabel").grid(row=3, column=0, sticky="w")

        # STOP and Bias OFF live in the header: always in the same place, whatever page is open
        self.btn_stop = ttk.Button(self.header, text="■  STOP", width=9, style="HeaderStop.TButton", command=self.on_stop)
        self.btn_bias_off = ttk.Button(self.header, text="Bias OFF", width=9, style="HeaderSoft.TButton",
                                       command=self.bias_all_off)       # both outputs
        self.btn_stop.place(relx=1.0, x=-16, rely=0.5, anchor="e")
        self.btn_bias_off.place(relx=1.0, x=-136, rely=0.5, anchor="e")
        self.header.reserve = 256

    # ---------------------------------------------------------------- map --
    def _build_map(self, main) -> None:
        col = ttk.Frame(main, style="App.TFrame")
        col.grid(row=0, column=0, sticky="nsew")
        col.columnconfigure(0, weight=1)
        col.rowconfigure(0, weight=1)
        f = self._card(col, "", padding=(18, 12, 18, 12), row=0, column=0, sticky="nsew")
        f.columnconfigure(0, weight=1)
        f.rowconfigure(1, weight=1)
        self.map_head = tk.StringVar(value="No chip loaded: step 1 on the right.")
        hr = ttk.Frame(f)
        hr.grid(row=0, column=0, sticky="ew")
        hr.columnconfigure(1, weight=1)
        ttk.Label(hr, text="Chip map", style="CardHead.TLabel").grid(row=0, column=0, sticky="w", padx=(0, 12))
        ttk.Label(hr, textvariable=self.map_head, style="Hint.TLabel").grid(row=0, column=1, sticky="w")
        self.btn_layout = ttk.Button(hr, text="Layout window  ⤢", style="Ghost.TButton", command=self.open_layout)
        self.btn_layout.grid(row=0, column=2, sticky="e")
        self.map = chip_map.ChipMap(f, self._map_click, self._map_hover)
        self.map.widget.grid(row=1, column=0, sticky="nsew", pady=(6, 4))
        lg = tk.Canvas(f, height=40, bg=T.SURFACE, highlightthickness=0, bd=0)
        lg.grid(row=2, column=0, sticky="ew")
        self._legend = lg
        lg.bind("<Configure>", lambda e: self._draw_legend())
        self._build_device(col)

    def _draw_legend(self) -> None:
        """Map legend, wrapped onto as many lines as the width needs."""
        c = self._legend
        c.delete("all")
        w = max(c.winfo_width(), 200)
        fs = T.FONTS["small"]
        items = (("dot", T.ACCENT, "selected"), ("dot", T.GREEN, "scanned"), ("dot", T.RED, "damaged / failed"),
                 ("dot", T.AMBER, "stopped"), ("star", T.ORANGE, "calibration"), ("fibres", T.MAGENTA, "fibre array (2 = input)"),
                 ("ring", T.MAGENTA, "input grating"), ("ring", T.GREEN, "output gratings"),
                 ("text", T.TEAL, "odd rings"), ("text", T.PURPLE, "even rings"), ("dash", T.ACCENT, "run area"))
        x, y = 2, 10
        for kind, colr, text in items:
            tid = c.create_text(0, 0, text=text, font=fs, anchor="w", fill=T.MUTED)
            tw = c.bbox(tid)[2] - c.bbox(tid)[0]
            sw = {"fibres": 40, "text": 20, "dash": 20}.get(kind, 12)
            if x + sw + 6 + tw > w and x > 2:
                x, y = 2, y + 19
            if kind == "dot":
                c.create_oval(x, y - 5, x + 10, y + 5, fill=colr, outline="")
            elif kind == "ring":
                c.create_oval(x, y - 5, x + 10, y + 5, outline=colr, width=2)
            elif kind == "star":
                c.create_text(x + 5, y, text="★", fill=colr, font=(fs[0], fs[1] + 2))
            elif kind == "fibres":
                for k in range(4):
                    c.create_oval(x + 10 * k, y - 4, x + 10 * k + 8, y + 4, outline=colr, width=1.5,
                                  fill=colr if k == 1 else T.SURFACE)
            elif kind == "text":
                c.create_text(x, y, text="A0" if colr == T.TEAL else "C0", fill=colr, anchor="w",
                              font=(fs[0], fs[1], "bold"))
            else:
                c.create_line(x, y, x + 18, y, fill=colr, dash=(4, 3), width=2)
            c.coords(tid, x + sw + 6, y)
            x += sw + 6 + tw + 16
        c.configure(height=y + 10)

    # -------------------------------------------------------- picked device --
    def _build_device(self, col) -> None:
        f = self._card(col, "", padding=(18, 12, 18, 14), row=1, column=0, sticky="ew", pady=(12, 0))
        f.columnconfigure(1, weight=1)
        self.dev_name = tk.StringVar(value="-")
        self.dev_badge = tk.Canvas(f, width=72, height=56, bg=T.SURFACE, highlightthickness=0, bd=0)
        self.dev_badge.grid(row=0, column=0, rowspan=2, sticky="nw", padx=(0, 14))
        self.dev_text = tk.StringVar(value="Pick a device on the map.")
        self.dev_label = ttk.Label(f, textvariable=self.dev_text, justify="left")
        self.dev_label.grid(row=0, column=1, sticky="ew")
        f.bind("<Configure>", lambda e: self.dev_label.configure(wraplength=max(e.width - 140, 200)))
        bar = ttk.Frame(f)
        bar.grid(row=1, column=1, sticky="w", pady=(8, 0))
        self.btn_goto = ttk.Button(bar, text="Go to", width=8, style="Accent.TButton", command=self.on_goto)
        self.btn_goto.grid(row=0, column=0)
        ttk.Checkbutton(bar, text="then optimize", variable=self.var("goto_then_opt")).grid(row=0, column=1, padx=(10, 16))
        self.btn_inscan = ttk.Button(bar, text="Add to scan", width=16, command=self.toggle_current)
        self.btn_inscan.grid(row=0, column=2)

    def _draw_badge(self, d) -> None:
        """The picked device's name on a rounded tile coloured by its rings."""
        c = self.dev_badge
        c.delete("all")
        if d is None:
            c.create_text(36, 28, text="–", fill=T.FAINT, font=T.FONTS["dev"])
            return
        col = {"odd": T.TEAL, "even": T.PURPLE}.get(d.parity, T.ACCENT)
        r, w, h = 12, 72, 56
        fill = T.mix(col, "#ffffff", 0.86)
        for x0, y0 in ((0, 0), (w - 2 * r, 0), (0, h - 2 * r), (w - 2 * r, h - 2 * r)):
            c.create_oval(x0, y0, x0 + 2 * r, y0 + 2 * r, fill=fill, outline="")
        c.create_rectangle(r, 0, w - r, h, fill=fill, outline="")
        c.create_rectangle(0, r, w, h - r, fill=fill, outline="")
        c.create_text(w / 2, h / 2 - 6, text=d.name, fill=col, font=T.FONTS["dev"])
        sub = f"{d.rings} ring{'s' if d.rings != 1 else ''}" if d.rings else f"{len(d.tips)} gratings"
        c.create_text(w / 2, h - 10, text=sub, fill=col, font=(T.FONTS["small"][0], 8))

    # ------------------------------------------------------------ 1  Chip --
    def _build_chip_page(self, p) -> None:
        ttk.Label(p, text="Load the chip's layout. The devices are found and named from it.", style="Head.TLabel").grid(
            row=0, column=0, sticky="w")
        r = ttk.Frame(p)
        r.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        r.columnconfigure(1, weight=1)
        self.btn_load = ttk.Button(r, text="Load GDS...", command=self.on_load)
        self.btn_load.grid(row=0, column=0)
        self.gds_name = tk.StringVar(value="no file loaded")
        ttk.Label(r, textvariable=self.gds_name, font=(self.fam, 10, "bold")).grid(row=0, column=1, sticky="w", padx=10)
        ttk.Label(r, text="Layer").grid(row=0, column=2)
        self.layer_box = ttk.Combobox(r, textvariable=self.var("layer"), width=6, values=["auto"], state="readonly")
        self.layer_box.grid(row=0, column=3, padx=(4, 0))
        self.layer_box.bind("<<ComboboxSelected>>", lambda e: self.reload_gds())
        self.chip_summary = tk.StringVar(value="" if g.gdstk else f"Reading GDS files needs gdstk:  {g.INSTALL_HINT}")
        ttk.Label(p, textvariable=self.chip_summary, wraplength=560, justify="left").grid(row=2, column=0, sticky="w", pady=(8, 0))

        rf = ttk.LabelFrame(p, text="Row names", padding=(10, 6))
        rf.grid(row=3, column=0, sticky="ew", pady=(14, 0))
        rf.columnconfigure(0, weight=1)
        self.rows_var = tk.StringVar()
        e = ttk.Entry(rf, textvariable=self.rows_var)
        e.grid(row=0, column=0, sticky="ew")
        e.bind("<Return>", lambda ev: self.on_rename())
        self.btn_rename = ttk.Button(rf, text="Rename", command=self.on_rename)
        self.btn_rename.grid(row=0, column=1, padx=(6, 0))
        ttk.Label(rf, text="Bottom row first, separated by commas. Devices are numbered from the left (C0, C1, ...); "
                           "\"F/H\" alternates F0, H0, F1, H1, ... Sample2 and ErLNSuperRadiance are named "
                           "automatically.", style="Hint.TLabel", wraplength=560, justify="left").grid(
            row=1, column=0, columnspan=2, sticky="w", pady=(4, 0))

        sf = ttk.LabelFrame(p, text="Rows of this chip", padding=(10, 6))
        sf.grid(row=4, column=0, sticky="ew", pady=(14, 0))
        sf.columnconfigure(0, weight=1)
        cols = (("row", "Row", 46), ("devs", "Devices", 92), ("grat", "Gratings", 66), ("rings", "Rings", 74),
                ("inp", "Input (fibre 2)", 104), ("out", "Measure on", 104))
        self.row_sheet = ttk.Treeview(sf, columns=[c[0] for c in cols], show="headings", height=7, selectmode="none")
        for key, text, w in cols:
            self.row_sheet.heading(key, text=text, anchor="w")
            self.row_sheet.column(key, width=w, minwidth=40, anchor="w", stretch=key in ("devs", "out"))
        self.row_sheet.tag_configure("odd", foreground=chip_map.ODD_COLOR)
        self.row_sheet.tag_configure("even", foreground=chip_map.EVEN_COLOR)
        self.row_sheet.grid(row=0, column=0, sticky="ew")
        ttk.Label(sf, text="Fibre array: 4 fibres 250 µm apart, 1-4 from the left; fibre 2 is the input. A device's "
                           "position is its input grating (the 2nd grating of 4, the left one of 2). Output: 2 gratings "
                           "-> fibre 3; odd number of rings -> fibres 1 + 3; even -> fibres 3 + 4 (rings counted from "
                           "the layout).", style="Hint.TLabel", wraplength=560, justify="left").grid(
            row=1, column=0, sticky="w", pady=(6, 0))

    # ------------------------------------------------------- 2  Calibrate --
    def _build_cal_page(self, p) -> None:
        how = ("Put fibre 2 on a device's input grating (arrows, then Optimize), click that device on the map, then add "
               "it below. The first time: 3 devices not in one row (e.g. A0, A5, E0); afterwards 2 are enough, and Go "
               "to (under the map) takes you to the next one.")
        ttk.Label(p, text=how, wraplength=560, justify="left").grid(row=0, column=0, sticky="w")
        mv = ttk.Frame(p)
        mv.grid(row=1, column=0, sticky="ew", pady=(10, 0))
        mv.columnconfigure(1, weight=1)
        # arrows
        af = ttk.LabelFrame(mv, text="Move the stage", padding=(8, 4))
        af.grid(row=0, column=0, sticky="nsw")
        self._icons = {d: arrow_icon(d, "#3c4043") for d in ("up", "down", "left", "right")}
        self.arrows = {}
        for d, (r, c, axis, sign) in {"up": (0, 1, "Y", +1), "left": (1, 0, "X", -1), "right": (1, 2, "X", +1),
                                      "down": (2, 1, "Y", -1)}.items():
            b = ttk.Button(af, image=self._icons[d], style="Arrow.TButton",
                           command=lambda a=axis, s=sign: self.on_jog(a, s))
            b.grid(row=r, column=c, padx=1, pady=1)
            self.arrows[d] = b
        sf = ttk.Frame(af)
        sf.grid(row=0, column=3, rowspan=3, sticky="ns", padx=(12, 0))
        ttk.Label(sf, text="Step").grid(row=0, column=0, sticky="w")
        ttk.Combobox(sf, textvariable=self.var("step_um"), values=STEP_CHOICES, width=6).grid(row=1, column=0, sticky="w")
        ttk.Label(sf, text="µm").grid(row=1, column=1, sticky="w", padx=(3, 0))
        ttk.Label(sf, text="left / right = X\nup / down = Y", style="Hint.TLabel", justify="left").grid(
            row=2, column=0, columnspan=2, sticky="w", pady=(6, 0))
        # optimize
        of = ttk.LabelFrame(mv, text="Optimize", padding=(8, 4))
        of.grid(row=0, column=1, sticky="nsew", padx=(10, 0))
        of.columnconfigure(0, weight=1)
        self.btn_opt = ttk.Button(of, text="Optimize here", command=self.on_optimize)
        self.btn_opt.grid(row=0, column=0, sticky="w")
        self.opt_state = tk.StringVar(value="Centres the fibre on the coupling peak (Settings: optimizer).")
        ttk.Label(of, textvariable=self.opt_state, style="Hint.TLabel", wraplength=230, justify="left").grid(
            row=1, column=0, sticky="nw", pady=(4, 0))

        cf = ttk.LabelFrame(p, text="Calibration points", padding=(8, 6))
        cf.grid(row=2, column=0, sticky="ew", pady=(10, 0))
        cf.columnconfigure(0, weight=1)
        r0 = ttk.Frame(cf)
        r0.grid(row=0, column=0, sticky="w")
        self.btn_add = ttk.Button(r0, text="Add as calibration point", command=self.on_add_point)
        self.btn_add.grid(row=0, column=0)
        ttk.Label(r0, text="fibre height (optional)").grid(row=0, column=1, padx=(12, 4))
        ttk.Label(cf, text="Double-click a point to change its height.", style="Hint.TLabel").grid(
            row=3, column=0, sticky="w", pady=(2, 0))
        self.z_entry = tk.StringVar()
        ttk.Entry(r0, textvariable=self.z_entry, width=8, justify="right").grid(row=0, column=2)
        ttk.Combobox(r0, textvariable=self.var("z_unit"), values=("µm", "mm"), width=4, state="readonly").grid(
            row=0, column=3, padx=(4, 0))
        cols = (("dev", "Device", 70), ("x", "Stage X (µm)", 105), ("y", "Stage Y (µm)", 105),
                ("z", "Height", 90), ("off", "Off the fit", 90))
        self.cal_tree = ttk.Treeview(cf, columns=[c[0] for c in cols], show="headings", height=3, selectmode="extended")
        for key, text, w in cols:
            self.cal_tree.heading(key, text=text, anchor="w")
            self.cal_tree.column(key, width=w, minwidth=50, anchor="w", stretch=key == "off")
        self.cal_tree.tag_configure("bad", foreground=RED)
        self.cal_tree.grid(row=1, column=0, sticky="ew", pady=(6, 4))
        self.cal_tree.bind("<Double-1>", self._edit_height)
        r2 = ttk.Frame(cf)
        r2.grid(row=2, column=0, sticky="ew")
        self.btn_remove = ttk.Button(r2, text="Remove", width=9, command=self.on_remove)
        self.btn_remove.grid(row=0, column=0)
        self.btn_clear = ttk.Button(r2, text="Clear all", width=9, command=self.on_clear)
        self.btn_clear.grid(row=0, column=1, padx=(4, 0))
        ttk.Label(r2, text="A bigger height reading means the fibre is").grid(row=0, column=2, padx=(14, 4))
        zb = ttk.Combobox(r2, textvariable=self.var("z_up"), values=("higher", "lower"), width=6, state="readonly")
        zb.grid(row=0, column=3)
        zb.bind("<<ComboboxSelected>>", lambda e: self.update_ui())
        self.fit_text = tk.StringVar(value="")
        self.fit_label = ttk.Label(p, textvariable=self.fit_text, wraplength=560, justify="left")
        self.fit_label.grid(row=3, column=0, sticky="w", pady=(8, 0))

    # ------------------------------------------------------ 3  Scan setup --
    def _build_setup_page(self, p) -> None:
        E = lambda parent, key, w=7: ttk.Entry(parent, textvariable=self.var(key), width=w, justify="right")
        df = ttk.LabelFrame(p, text="Devices to scan", padding=(8, 6))
        df.grid(row=0, column=0, sticky="ew")
        df.columnconfigure(0, weight=1)
        sb = ttk.Frame(df)
        sb.grid(row=0, column=0, sticky="w")
        self.sel_btns = []
        for k, (text, cmd) in enumerate((("All", self.select_all), ("None", self.select_none),
                                         ("Row of the picked device", self.select_row),
                                         ("Its column", self.select_column))):
            b = ttk.Button(sb, text=text, command=cmd)
            b.grid(row=0, column=k, padx=(0 if k == 0 else 4, 0))
            self.sel_btns.append(b)
        self.sel_text = tk.StringVar(value="")
        ttk.Label(df, textvariable=self.sel_text, wraplength=560, justify="left").grid(row=1, column=0, sticky="w", pady=(6, 2))
        ttk.Checkbutton(df, text="Every other row right to left (shorter moves)", variable=self.var("snake"),
                        command=self.update_ui).grid(row=2, column=0, sticky="w")
        ttk.Checkbutton(df, text="Group by output cables (move them only once)", variable=self.var("group_cabling"),
                        command=self.update_ui).grid(row=3, column=0, sticky="w")

        sf = ttk.LabelFrame(p, text="Laser scan", padding=(8, 6))
        sf.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        sf.columnconfigure(1, weight=1)
        r = ttk.Frame(sf)
        r.grid(row=0, column=0, columnspan=3, sticky="w")
        ttk.Label(r, text="From").grid(row=0, column=0)
        E(r, "scan_begin_nm", 8).grid(row=0, column=1, padx=4)
        ttk.Label(r, text="to").grid(row=0, column=2)
        E(r, "scan_end_nm", 8).grid(row=0, column=3, padx=4)
        ttk.Label(r, text="nm   at").grid(row=0, column=4)
        E(r, "scan_speed_nm_s", 6).grid(row=0, column=5, padx=4)
        ttk.Label(r, text="nm/s").grid(row=0, column=6)
        ttk.Label(sf, text="Folder").grid(row=1, column=0, sticky="w", pady=(6, 0))
        ttk.Entry(sf, textvariable=self.var("save_dir")).grid(row=1, column=1, sticky="ew", padx=4, pady=(6, 0))
        ttk.Button(sf, text="Browse...", command=self.on_browse).grid(row=1, column=2, pady=(6, 0))
        r2 = ttk.Frame(sf)
        r2.grid(row=2, column=0, columnspan=3, sticky="w", pady=(6, 0))
        ttk.Label(r2, text="File name prefix").grid(row=0, column=0)
        ttk.Entry(r2, textvariable=self.var("prefix"), width=10).grid(row=0, column=1, padx=4)
        self.file_preview = tk.StringVar()
        ttk.Label(r2, textvariable=self.file_preview, style="Hint.TLabel").grid(row=0, column=2, padx=(4, 0))
        r3 = ttk.Frame(sf)
        r3.grid(row=3, column=0, columnspan=3, sticky="w", pady=(6, 0))
        ttk.Label(r3, text="Save").grid(row=0, column=0)
        for k, (val, text) in enumerate((("both", "both detectors"), ("1", "detector 1 only"), ("2", "detector 2 only"))):
            ttk.Radiobutton(r3, text=text, value=val, variable=self.var("scan_save_dets")).grid(row=0, column=k + 1, padx=(8, 0))

        bf = ttk.LabelFrame(p, text="Bias before each scan", padding=(8, 6))
        bf.grid(row=2, column=0, sticky="ew", pady=(8, 0))
        r = ttk.Frame(bf)
        r.grid(row=0, column=0, sticky="w")
        ttk.Combobox(r, textvariable=self.var("bias_ch"), values=hw.SUPPLY_CHANNELS, width=5, state="readonly").grid(row=0, column=0)
        ttk.Label(r, text="from").grid(row=0, column=1, padx=(8, 4))
        E(r, "bias_from", 6).grid(row=0, column=2)
        ttk.Label(r, text="to").grid(row=0, column=3, padx=4)
        E(r, "bias_to", 6).grid(row=0, column=4)
        ttk.Label(r, text="V, steps of").grid(row=0, column=5, padx=4)
        E(r, "bias_step", 5).grid(row=0, column=6)
        ttk.Label(r, text="V").grid(row=0, column=7, padx=(3, 0))
        r = ttk.Frame(bf)
        r.grid(row=1, column=0, sticky="w", pady=(6, 0))
        ttk.Label(r, text="wait").grid(row=0, column=0)
        E(r, "bias_settle", 5).grid(row=0, column=1, padx=4)
        ttk.Label(r, text="s after each step;  current limit").grid(row=0, column=2)
        E(r, "bias_limit_a", 6).grid(row=0, column=3, padx=4)
        ttk.Label(r, text="A").grid(row=0, column=4)
        r = ttk.Frame(bf)
        r.grid(row=2, column=0, sticky="w", pady=(6, 0))
        ttk.Radiobutton(r, text="Target power", value="power", variable=self.var("bias_target"),
                        command=self.update_ui).grid(row=0, column=0, sticky="w")
        self.w_tp = [E(r, "target_lo_uw", 6), E(r, "target_hi_uw", 6)]
        self.w_tp[0].grid(row=0, column=1, padx=(6, 4))
        ttk.Label(r, text="to").grid(row=0, column=2)
        self.w_tp[1].grid(row=0, column=3, padx=4)
        ttk.Label(r, text="µW on the power meter").grid(row=0, column=4, columnspan=3, sticky="w")
        ttk.Radiobutton(r, text="Target voltage", value="voltage", variable=self.var("bias_target"),
                        command=self.update_ui).grid(row=1, column=0, sticky="w", pady=(4, 0))
        self.w_tv = [E(r, "target_lo_v", 6), E(r, "target_hi_v", 6)]
        self.w_tv[0].grid(row=1, column=1, padx=(6, 4), pady=(4, 0))
        ttk.Label(r, text="to").grid(row=1, column=2, pady=(4, 0))
        self.w_tv[1].grid(row=1, column=3, padx=4, pady=(4, 0))
        ttk.Label(r, text="V on detector").grid(row=1, column=4, pady=(4, 0))
        self.w_tdet = ttk.Combobox(r, textvariable=self.var("target_det"), values=("1", "2"), width=3, state="readonly")
        self.w_tdet.grid(row=1, column=5, padx=(4, 0), pady=(4, 0))
        ttk.Checkbutton(bf, text="Skip the scan if no bias voltage reaches the target", variable=self.var("skip_oor")).grid(
            row=3, column=0, sticky="w", pady=(6, 0))

        cf = ttk.LabelFrame(p, text="Checks", padding=(8, 6))
        cf.grid(row=3, column=0, sticky="ew", pady=(8, 0))
        r = ttk.Frame(cf)
        r.grid(row=0, column=0, sticky="w")
        ttk.Label(r, text="Damaged below").grid(row=0, column=0)
        E(r, "damaged_nw", 6).grid(row=0, column=1, padx=4)
        ttk.Label(r, text="nW;   moves stay within").grid(row=0, column=2)
        E(r, "margin_um", 6).grid(row=0, column=3, padx=4)
        ttk.Label(r, text="µm of the selected devices").grid(row=0, column=4)
        ttk.Checkbutton(cf, text="Save each scan while moving to and optimizing the next device (faster)",
                        variable=self.var("overlap")).grid(row=1, column=0, sticky="w", pady=(6, 0))
        for key in ("prefix", "save_dir", "scan_save_dets"):
            self.var(key).trace_add("write", lambda *_: self.update_ui())

    # ------------------------------------------------------------- 4  Run --
    def _build_run_page(self, p) -> None:
        box = ttk.Frame(p)
        box.grid(row=0, column=0, sticky="ew")
        box.columnconfigure(0, weight=1)
        ck = self.check_frame = ttk.LabelFrame(box, text="Before the run")
        ck.grid(row=1, column=0, sticky="ew")
        self.check_rows = []
        for i in range(7):
            sym, txt = tk.StringVar(), tk.StringVar()
            a = ttk.Label(ck, textvariable=sym, width=2, font=(self.fam, 10, "bold"))
            a.grid(row=i, column=0, sticky="nw")
            b = ttk.Label(ck, textvariable=txt, wraplength=540, justify="left")
            b.grid(row=i, column=1, sticky="w")
            self.check_rows.append((sym, txt, a, b))
        # while / after a run the checklist folds into one line (more room for the results)
        self.check_line = ttk.Frame(box)
        self.check_line.columnconfigure(0, weight=1)
        self.check_short = tk.StringVar()
        ttk.Label(self.check_line, textvariable=self.check_short, style="Hint.TLabel").grid(row=0, column=0, sticky="w")
        self.btn_checks = ttk.Button(self.check_line, text="Show the checks", style="Ghost.TButton",
                                     command=self._toggle_checks)
        self.btn_checks.grid(row=0, column=1, sticky="e")
        self._checks_open = False
        bar = ttk.Frame(p)
        bar.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        bar.columnconfigure(2, weight=1)
        self.btn_run = ttk.Button(bar, text="Run", style="Run.TButton", command=self.on_run)
        self.btn_run.grid(row=0, column=0)
        self.btn_run_stop = ttk.Button(bar, text="Stop", width=8, command=self.on_stop)
        self.btn_run_stop.grid(row=0, column=1, padx=8)
        self.run_bar = ttk.Progressbar(bar, maximum=1.0)
        self.run_bar.grid(row=0, column=2, sticky="ew")
        self.run_status = tk.StringVar(value="")
        ttk.Label(p, textvariable=self.run_status, font=(self.fam, 10, "bold"), wraplength=560, justify="left").grid(
            row=2, column=0, sticky="w", pady=(6, 4))
        cols = (("dev", "Device", 62), ("res", "Result", 110), ("opt", "Optimized", 84), ("bias", "Bias", 56),
                ("biased", "Biased", 72), ("after", "After scan", 84), ("file", "File / note", 120))
        tf = ttk.Frame(p)
        tf.grid(row=3, column=0, sticky="nsew")
        tf.columnconfigure(0, weight=1)
        tf.rowconfigure(0, weight=1)
        self.res_tree = ttk.Treeview(tf, columns=[c[0] for c in cols], show="headings", height=6, selectmode="browse")
        for key, text, w in cols:
            self.res_tree.heading(key, text=text, anchor="w")
            self.res_tree.column(key, width=w, minwidth=40, anchor="w", stretch=key in ("res", "file"))
        for tag, col in (("bad", RED), ("warn", AMBER), ("run", BLUE), ("ok", INK)):
            self.res_tree.tag_configure(tag, foreground=col)
        ys = ttk.Scrollbar(tf, command=self.res_tree.yview)
        self.res_tree.configure(yscrollcommand=ys.set)
        self.res_tree.grid(row=0, column=0, sticky="nsew")
        ys.grid(row=0, column=1, sticky="ns")
        self.res_tree.bind("<<TreeviewSelect>>", self._res_pick)
        p.rowconfigure(3, weight=1)

        pf = ttk.Frame(p)
        pf.grid(row=4, column=0, sticky="ew", pady=(8, 0))
        pf.columnconfigure(0, weight=1)
        self.scan_plot = None
        if ln_scanview.HAVE_MPL:
            from matplotlib.figure import Figure
            from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
            fig = Figure(figsize=(5.6, 1.3), dpi=96)
            fig.patch.set_facecolor("#ffffff")
            ax1 = fig.add_axes([0.09, 0.26, 0.82, 0.6])
            ax2 = ax1.twinx()
            cv = FigureCanvasTkAgg(fig, master=pf)
            cv.get_tk_widget().grid(row=0, column=0, sticky="ew")
            self.scan_plot = (fig, ax1, ax2, cv)
            self._draw_scan_plot(None)
        vb = ttk.Frame(p)
        vb.grid(row=5, column=0, sticky="w", pady=(4, 0))
        self.btn_view = ttk.Button(vb, text="Open last scan in viewer", command=self.on_view_scan)
        self.btn_view.grid(row=0, column=0)
        ttk.Button(vb, text="Open a saved scan...", command=self.on_view_file).grid(row=0, column=1, padx=6)
        ttk.Button(vb, text="Open the folder", command=self.on_open_folder).grid(row=0, column=2)

    # ------------------------------------------------------- 5  Q factors --
    def _build_q_page(self, p) -> None:
        self.err_file = LOG_FILE
        self.qpage = chip_q.QPage(p, self)

    # ============================================================ plumbing ==
    def log(self, msg: str, tag=None) -> None:
        """Safe from any thread."""
        line = f"{datetime.now():%H:%M:%S}  {msg}\n"
        try:
            with LOG_FILE.open("a", encoding="utf-8") as f:
                f.write(f"{datetime.now():%Y-%m-%d} {line}")
        except OSError:
            pass
        self.q.put(lambda: self._append(line, tag))

    def _append(self, line: str, tag) -> None:
        self.text.configure(state="normal")
        self.text.insert("end", line, tag or ())
        self.text.see("end")
        self.text.configure(state="disabled")

    def post(self, fn) -> None:
        self.q.put(fn)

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
            try:
                self.root.after(50, self._pump)
            except tk.TclError:
                pass

    def run_job(self, kind: str, work, done=None) -> bool:
        """Run work() on a thread; done(result, exc) on the Tk thread. False if something else is running."""
        if self.busy:
            return False
        self.abort.clear()
        self.busy = kind
        self.update_ui()

        def runner():
            result, exc = None, None
            try:
                result = work()
            except hw.Aborted as e:
                exc = e
                self.log(str(e), "warn")
            except Exception as e:                       # noqa: BLE001 - shown to the user
                exc = e
                self.log(f"ERROR: {e}", "err")

            def finish():
                self.busy = None
                if done:
                    done(result, exc)
                self.update_ui()
            self.post(finish)

        threading.Thread(target=runner, daemon=True).start()
        return True

    def fail(self, e: Exception) -> None:
        self.log(str(e), "err")
        self.root.bell()

    def _motion(self) -> tuple:
        return (self.num("speed_mm_s", "Speed", 0.005, hw.MOTOR_SPEED_LIMIT_MM_S),
                self.num("accel_mm_s2", "Acceleration", 0.01, hw.MOTOR_ACCEL_LIMIT_MM_S2))

    # ========================================================== instruments ==
    def toggle_motors(self, then=None) -> None:
        if self.axes is not None:
            for ax in self.axes.values():
                ax.close()
            self.axes, self.last_pos, self.motors_homed = None, None, None
            if self.opt_memory is not None:
                self.opt_memory.clear()
            self.pos_x.set("X        ---")
            self.pos_y.set("Y        ---")
            self.pos_note.set("motors not connected")
            self.log("Motors disconnected.")
            self.update_ui()
            return
        try:
            speed, accel = self._motion()
        except ValueError as e:
            return self.fail(e)

        def work():
            axes = hw.make_axes(self.sim)
            opened = []
            try:
                for ax in axes.values():
                    ax.speed_mm_s, ax.accel_mm_s2 = speed, accel
                    ax.open(self.log)
                    opened.append(ax)
                    p = ax.position_um()
                    self.log(f"Motor {ax.name} (S/N {ax.serial}) connected, " +
                             (f"homed: {p:.2f} µm is absolute" if ax.homed else
                              f"NOT homed: counter set to {p:.2f} µm (Home motors makes positions absolute and lets "
                              "the calibration survive a restart)"))
            except Exception:
                for ax in opened:
                    ax.close()
                raise
            self._push_positions(axes)
            return axes

        def done(axes, exc):
            if exc is None:
                self.axes = axes
                homed = all(ax.homed for ax in axes.values())
                self.motors_homed = homed
                if self.opt_memory is not None:
                    self.opt_memory.clear()
                if self.session.motors_connected(homed):
                    self.log("Calibration cleared: the motors connected un-homed, so their positions were "
                             "re-labelled. Calibrate again (or home the motors first).", "warn")
                    self._save_profile()
            if then:
                self.root.after(10, then)
        self.run_job("connect", work, done)

    def toggle_meter(self, then=None) -> None:
        if self.meter is not None:
            self._disconnect_meter()
            self.log("Power meter disconnected.")
            self.update_ui()
            return
        try:
            wl = self.num("pm_wavelength_nm", "Power meter wavelength", 400, 1700)
            avg = int(self.num("pm_averaging", "Power meter averaging", 1, 3000))
        except ValueError as e:
            return self.fail(e)

        def work():
            m = hw.make_power_meter(self.sim)
            m.open(self.log, wl, avg)
            self.log(f"Power meter: {m.summary()}")
            return m

        def done(m, exc):
            if exc is None:
                self.meter = m
                self.monitor = hw.PowerMonitor(m, self._power_cb, self._meter_error)
                self.monitor.start()
            if then:
                self.root.after(10, then)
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
        self.trace.clear()
        self._recent.clear()
        self.max_w = None
        self.pw_big.set("---")
        self.pw_small.set("power meter not connected")
        self.pw_max.set("max ---")
        self._draw_trace()

    def _meter_error(self, e: Exception) -> None:
        def apply():
            self.log(f"ERROR: power meter stopped responding ({e}); disconnecting it", "err")
            if self.busy is None:
                self._disconnect_meter()
                self.update_ui()
        self.post(apply)

    def toggle_laser(self, then=None) -> None:
        if self.scanner is not None:
            if self._det_stop:
                self._det_stop.set()
            self.scanner.close()
            self.scanner = None
            for v in self.det_live.values():
                v.set("---")
            self.log("Laser disconnected.")
            self.update_ui()
            return

        def work():
            sc = hw.make_scanner(self.sim)
            sc.open(self.log)
            return sc

        def done(sc, exc):
            if exc is None:
                self.scanner = sc
                self._start_detector_poll(sc)
            if then:
                self.root.after(10, then)
        self.run_job("connect", work, done)

    def _start_detector_poll(self, sc) -> None:
        if self._det_stop:
            self._det_stop.set()
        stop = self._det_stop = threading.Event()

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

    def _show_detectors(self, vals) -> None:
        if self.scanner is None:
            return
        for i, k in enumerate((1, 2)):
            self.det_live[k].set("(in use)" if vals is None else "read error" if vals == "error"
                                 else f"{vals[i]:8.4f} V")

    def toggle_supply(self, then=None) -> None:
        if self.supply is not None:
            mon, sup = self.supply_mon, self.supply
            self.supply_mon = self.supply = None
            self.supply_trouble = None
            if mon:
                mon.stop()
            if sup:
                try:
                    sup.close()
                except Exception:
                    pass
            for ch in hw.SUPPLY_CHANNELS:
                self.bias_live[ch].set(f"{ch}  ---")
            self.bias_note.set("")
            self.log("Bias supply disconnected (its outputs were left as they are).")
            self.update_ui()
            return

        def work():
            sup = hw.make_supply(self.sim)
            sup.open(self.log)
            return sup

        def done(sup, exc):
            if exc is None:
                self.supply = sup
                self.supply_trouble = None
                self.supply_mon = hw.SupplyMonitor(sup, self._supply_cb, self._supply_trouble, self._supply_ok)
                self.supply_mon.start()
                self._show_supply(sup.last)
            if then:
                self.root.after(10, then)
        self.run_job("connect", work, done)

    def _supply_cb(self, r: dict) -> None:
        sup = self.supply
        self.post(lambda: self._show_supply(r) if self.supply is sup else None)

    def _supply_trouble(self, e: Exception, secs: float) -> None:
        sup = self.supply

        def apply():
            if self.supply is not sup or sup is None:
                return
            if self.supply_trouble is None:
                self.log(f"Bias supply: NOT ANSWERING ({e}); staying connected and retrying", "err")
            self.supply_trouble = secs
            self.bias_note.set(f"not answering ({secs:.0f} s), retrying")
            self.update_ui()
        self.post(apply)

    def _supply_ok(self, secs: float) -> None:
        def apply():
            self.supply_trouble = None
            self.bias_note.set("")
            self.log(f"Bias supply: answering again (after {secs:.0f} s)")
            self.update_ui()
        self.post(apply)

    def _show_supply(self, r: dict) -> None:
        for ch in hw.SUPPLY_CHANNELS:
            c = (r or {}).get(ch)
            if not c:
                self.bias_live[ch].set(f"{ch}  ---")
                continue
            on = c.get("on")
            state = "" if on is None else ("OFF" if not on else ("CC!" if c.get("cc") else "ON"))
            self.bias_live[ch].set(f"{ch} {c['v']:6.3f} V {state}")

    def bias_all_off(self) -> None:
        sup = self.supply
        if sup is None:
            return
        if self.busy == "row":                           # a run would switch it back on at the next device
            self.abort.set()
            self.log("Bias OFF: the run is stopped too", "warn")

        def off():
            for ch in hw.SUPPLY_CHANNELS:
                try:
                    sup.set_output(ch, False, self.log)
                except Exception as e:                   # noqa: BLE001
                    self.log(f"ERROR: {e}", "err")
            if self.supply_mon:
                self.supply_mon.refresh()
        threading.Thread(target=off, daemon=True).start()

    def connect_all(self) -> None:
        todo = [fn for fn, dev in ((self.toggle_motors, self.axes), (self.toggle_meter, self.meter),
                                   (self.toggle_laser, self.scanner), (self.toggle_supply, self.supply)) if dev is None]

        def nxt(i=0):
            if i < len(todo) and self.busy is None:
                todo[i](then=lambda: nxt(i + 1))
        nxt()

    # ================================================================ live ==
    def _power_cb(self, t: float, w: float) -> None:
        self.q.put(lambda: self._on_power(t, w))

    def _on_power(self, t: float, w: float) -> None:
        if self.meter is None:
            return
        self.trace.append((t, w))
        while self.trace and t - self.trace[0][0] > TRACE_SECONDS:
            self.trace.popleft()
        val, dbm = format_power(w)
        self.pw_big.set(val)
        self.pw_small.set(dbm)
        self._recent.append(w)
        med = sorted(self._recent)[len(self._recent) // 2]
        if len(self._recent) >= 3 and (self.max_w is None or med > self.max_w):
            self.max_w = med
            self.pw_max.set(f"max {short_power(med)}")
        self._draw_trace()

    def _reset_max(self) -> None:
        self.max_w = None
        self._recent.clear()
        self.pw_max.set("max ---")

    def _draw_trace(self) -> None:
        """Sparkline of the last 30 s of power: soft area under an accent line, latest value as a dot."""
        c = self.trace_c
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        pts = list(self.trace)
        if len(pts) < 2 or w < 60:
            c.create_text(w / 2, h / 2, text="power, last 30 s", fill=T.FAINT, font=T.FONTS["small"])
            return
        t1 = pts[-1][0]
        ys = [p for _, p in pts]
        lo, hi = min(ys), max(ys)
        pad = (hi - lo) * 0.12 or abs(hi) * 0.01 or 1e-9
        lo, hi = max(lo - pad, 0.0), hi + pad
        top, bot = 16, h - 4
        xy = [(4 + (t - t1 + TRACE_SECONDS) / TRACE_SECONDS * (w - 12), bot - (p - lo) / (hi - lo) * (bot - top))
              for t, p in pts]
        for k in range(1, 4):                                       # faint grid
            y = top + (bot - top) * k / 4
            c.create_line(4, y, w - 4, y, fill="#eef1f7")
        c.create_polygon(*[v for q in [(xy[0][0], bot)] + xy + [(xy[-1][0], bot)] for v in q],
                         fill=T.mix(T.ACCENT, "#ffffff", 0.86), outline="")
        c.create_line(*[v for q in xy for v in q], fill=T.ACCENT, width=2, smooth=False, capstyle="round")
        x, y = xy[-1]
        c.create_oval(x - 4, y - 4, x + 4, y + 4, fill=T.ACCENT, outline="#ffffff", width=1.5)
        c.create_text(6, 2, anchor="nw", text=short_power(hi), fill=T.FAINT, font=(self.fam, 8))
        c.create_text(w - 6, 2, anchor="ne", text="last 30 s", fill=T.FAINT, font=(self.fam, 8))

    def _push_positions(self, axes: dict) -> None:
        """Read the encoders (from the job thread that owns the motors) and show them."""
        try:
            x, y = axes["X"].position_um(), axes["Y"].position_um()
            homed = all(ax.homed for ax in axes.values())
        except Exception:
            return

        def apply():
            self.pos_x.set(f"X {x:12,.2f} µm")
            self.pos_y.set(f"Y {y:12,.2f} µm")
            self.pos_note.set("homed (absolute)" if homed else "not homed")
            self.last_pos = (x, y)
            self._refresh_map()
        self.post(apply)

    # =============================================================== stage ==
    def on_stop(self) -> None:
        self.abort.set()

    def on_jog(self, axis: str, sign: int) -> None:
        if self.axes is None or self.busy:
            return
        try:
            step = self.num("step_um", "Step", 0.01, hw.MAX_STEP_UM)
            speed, accel = self._motion()
        except ValueError as e:
            return self.fail(e)
        inv = self.var("invert_x" if axis == "X" else "invert_y").get()
        delta = step * sign * (-1 if inv else 1)
        axes = self.axes

        def work():
            ax = axes[axis]
            ax.set_motion(speed, accel)
            try:
                ax.move_by_um(delta, self.abort)
            finally:
                self._push_positions(axes)
        self.run_job("move", work)

    def on_home(self) -> None:
        if self.axes is None or self.busy:
            return
        axes = self.axes
        were_homed = all(ax.homed for ax in axes.values())
        msg = ("Homing drives X and Y backwards until each actuator reaches its limit switch (up to the whole 25 mm), "
               f"makes that end 0, then moves both to {hw.HOME_THEN_GO_TO_UM:,.0f} µm, the middle of the travel.\n\n"
               "RAISE THE FIBRE CLEAR of the chip first: the stage moves a long way under it.\n\n"
               + ("" if were_homed else "Homing changes the positions: an existing calibration is cleared.\n\n")
               + "Home both motors now?")
        if not messagebox.askokcancel("Home motors", msg, icon="warning", parent=self.root):
            return
        try:
            speed, accel = self._motion()
        except ValueError as e:
            return self.fail(e)

        def work():
            failed = threading.Event()
            stop = hw.AnyEvent(self.abort, failed)
            errors: dict = {}

            def run_both(fn):
                def one(ax):
                    try:
                        fn(ax)
                    except Exception as e:               # noqa: BLE001
                        errors[ax.name] = e
                        failed.set()
                ts = [threading.Thread(target=one, args=(ax,), daemon=True) for ax in axes.values()]
                for t in ts:
                    t.start()
                for t in ts:
                    t.join()
                self._push_positions(axes)
                if errors:
                    real = [e for e in errors.values() if not isinstance(e, hw.Aborted)]
                    raise real[0] if real else next(iter(errors.values()))

            run_both(lambda ax: (ax.set_motion(speed, accel), ax.home(stop, self.log)))
            self.log("Motors homed: positions are absolute now (and stay so while the K-Cubes keep power).", "ok")
            run_both(lambda ax: ax.move_to_um(hw.HOME_THEN_GO_TO_UM, stop))

        def done(_r, _exc):
            if self.opt_memory is not None:
                self.opt_memory.clear()
            now = all(ax.homed for ax in axes.values())
            self.motors_homed = now
            if self.session.homing_done(were_homed):
                self.log("Calibration cleared: homing changed the position counters. Calibrate again.", "warn")
                self._save_profile()
        self.run_job("home", work, done)

    # ============================================================ optimize ==
    def _opt_config(self) -> "opt.OptimizerConfig":
        cfg = opt.OptimizerConfig(
            half_width_um=self.num("opt_half_width_um", "Optimizer scan half-width", 2.0, 25.0),
            spacing_um=self.num("opt_spacing_um", "Optimizer point spacing", 0.1, 5.0),
            readings=int(self.num("opt_readings", "Optimizer readings per point", 1, 50)),
            max_move_um=self.num("opt_max_move_um", "Optimizer largest single move", 0.1, 20.0),
            settle_s=self.num("opt_settle_s", "Optimizer settle time", 0.0, 5.0),
            lash_um=self.num("opt_lash_um", "Backlash allowance", 0.0, 24.0))
        if ln_row.NEW_OPTIMIZER:
            cfg.accept_frac = self.num("opt_accept_pct", "Optimizer 'end within'", 0.5, 50.0) / 100.0
        cfg.refine_half_width_um = max(min(3.0, cfg.half_width_um), 2 * cfg.spacing_um)
        cfg.check()
        return cfg

    def _adopt_lash(self, res, cfg) -> None:
        lash = getattr(res, "lash_um", None)
        if lash is not None and lash > cfg.lash_um + 1e-9:
            try:
                current = float(self.var("opt_lash_um").get())
            except ValueError:
                current = cfg.lash_um
            if lash > current + 1e-9:
                self.var("opt_lash_um").set(f"{lash:g}")
                self.log(f"Backlash allowance raised to {lash:g} µm (Settings): the stage needed more to come back "
                         "to the same spot", "warn")

    def on_optimize(self) -> None:
        if self.axes is None or self.monitor is None or self.busy:
            return
        try:
            cfg = self._opt_config()
            speed, accel = self._motion()
        except ValueError as e:
            return self.fail(e)
        axes, monitor, memory = self.axes, self.monitor, self.opt_memory
        self.opt_state.set("Optimizing ...")

        def report(d: dict) -> None:
            self.post(lambda: self.opt_state.set(f"Optimizing: {d.get('note', '')}, {short_power(d.get('power_w'))}"))

        def work():
            for ax in axes.values():
                ax.set_motion(speed, accel)
            io = ln_row.optimizer_io(axes, monitor.read_now, self.log, report, self.abort,
                                     after_move=lambda: self._push_positions(axes), memory=memory)
            monitor.pause()
            try:
                return opt.ScanFitOptimizer(cfg, io).run()
            finally:
                monitor.resume()
                self._push_positions(axes)

        def done(res, exc):
            if exc is None:
                note = getattr(res, "note", "")
                self.opt_state.set(f"{'Done' if res.converged else 'Stopped'} at {short_power(res.final_w)}: "
                                   + res.reason + (f"; {note}" if note else ""))
                self._adopt_lash(res, cfg)
            elif isinstance(exc, hw.Aborted):
                self.opt_state.set("Stopped.")
            else:
                self.opt_state.set(f"Failed: {exc}")
        self.run_job("optimize", work, done)

    # ================================================================ chip ==
    def on_load(self) -> None:
        start = Path(self.settings["gds"]).parent if self.settings["gds"] else HERE
        f = filedialog.askopenfilename(parent=self.root, title="Chip layout (GDS)", initialdir=str(start),
                                       filetypes=[("GDS layout", "*.gds *.GDS *.gds2 *.gdsii"), ("All files", "*.*")])
        if f:
            self.var("layer").set("auto")
            self.load_gds(Path(f))

    def reload_gds(self) -> None:
        if self.session.layout is not None:
            self.load_gds(self.session.layout.path)

    def load_gds(self, path: Path, quiet: bool = False) -> None:
        if self._loading or self.busy == "row":
            return
        if not path.exists():
            self.chip_summary.set(f"{path.name} was not found: load the chip's GDS file.")
            if not quiet:
                self.log(f"{path} does not exist", "err")
            return
        try:
            layer = g.parse_layer(self.var("layer").get())
        except ValueError as e:
            return self.fail(e)
        self._loading = True
        self.chip_summary.set(f"Reading {path.name} ...")
        self.update_ui()

        def work():
            try:
                lay = g.read_gds(path, layer)
            except Exception as e:                       # noqa: BLE001 - shown to the user
                self.post(lambda err=e: self._load_failed(err))
                return
            self.post(lambda: self._loaded(lay))
        threading.Thread(target=work, daemon=True).start()

    def _load_failed(self, e: Exception) -> None:
        self._loading = False
        self.chip_summary.set(str(e))
        self.log(str(e), "err")
        self.update_ui()

    def _loaded(self, lay) -> None:
        self._loading = False
        self.settings["gds"] = str(lay.path)
        prof = g.load_profile(g.profile_path(PROFILE_DIR, lay.path))
        for m in self.session.set_layout(lay, prof, self.motors_homed):
            self.log(m, "warn" if "not restored" in m else None)
        self.layer_box.configure(values=["auto"] + [f"{l}/{d}" for l, d in sorted(lay.layers)])
        self.gds_name.set(lay.path.name)
        self.rows_var.set(", ".join(lay.row_names))
        self.chip_summary.set(lay.summary() + f". Layer {lay.layer[0]}/{lay.layer[1]}.")
        self.log(f"Chip: {lay.path.name}: {lay.summary()}")
        self._fill_row_sheet()
        miss = [d.name for d in lay.devices if len(d.tips) == 4 and not d.rings]
        if miss:
            self.log(f"Rings could not be counted on {', '.join(miss[:8])}{' ...' if len(miss) > 8 else ''}: their "
                     "output fibres are unknown (check them yourself)", "warn")
        self.map.draw_layout(lay)
        self._save_profile()
        self.update_ui()

    def _fill_row_sheet(self) -> None:
        t = self.row_sheet
        t.delete(*t.get_children())
        lay = self.session.layout
        if lay is None:
            return
        for i, r in enumerate(reversed(lay.row_table())):        # top row of the chip first, as on the map
            rings = r["rings"] + (f"  ({r['parity']})" if r["parity"] else "")
            t.insert("", "end", values=(r["row"], f"{r['devices']}  ({r['names']})", r["gratings"], rings,
                                        r["input"], r["outputs"]),
                     tags=(r["parity"],) if r["parity"] in ("odd", "even") else ())

    def _save_profile(self) -> None:
        s = self.session
        if s.layout is None:
            return
        try:
            g.save_profile(g.profile_path(PROFILE_DIR, s.layout.path), s.layout, s.points, **s.profile_extra())
        except OSError as e:
            self.log(f"Could not save the chip profile ({e})", "err")

    def on_rename(self) -> None:
        s = self.session
        if s.layout is None:
            return
        parts = [x.strip() for x in self.rows_var.get().replace(";", ",").split(",") if x.strip()]
        if len(parts) == 1 and " " in parts[0]:
            parts = parts[0].split()
        try:
            s.rename_rows(parts)
        except ValueError as e:
            return self.fail(e)
        self.rows_var.set(", ".join(s.layout.row_names))
        self.log(f"Rows named {', '.join(s.layout.row_names)} (bottom to top)")
        self._fill_row_sheet()
        self.map.draw_layout(s.layout)
        self._save_profile()
        self.update_ui()

    # ---------------------------------------------------- map / selection --
    def _map_click(self, i: int, toggle: bool) -> None:
        self.session.current = i
        if toggle and self.busy != "row":
            self.session.toggle([i])
        self._save_profile()
        self.update_ui()

    def _map_hover(self, i) -> None:
        self._refresh_map()
        s = self.session
        if s.layout is None:
            return
        if i is None:
            self.map_head.set(self._map_title())
        else:
            d = s.layout.devices[i]
            st = s.results.get(d.name)
            self.map_head.set(f"{d.name}:  row {s.layout.row_names[d.line]}, {ordinal(d.col + 1)} from the left"
                              + ("  (selected)" if i in s.selected else "") + (f"  -  last run: {st}" if st else ""))

    def _map_title(self) -> str:
        s = self.session
        if s.layout is None:
            return "No chip loaded: step 1 on the right."
        return f"{s.layout.path.name}:  {len(s.layout.devices)} devices,  {len(s.selected)} selected for the scan"

    def _refresh_map(self) -> None:
        """Redraw the map's markers soon (coalesces many updates into one redraw)."""
        if self._map_pending:
            return
        self._map_pending = True

        def go():
            self._map_pending = False
            s = self.session
            fibre = self._fibre_layout()
            q = self.qpage.device_values() if self.var("q_map").get() and hasattr(self, "qpage") else None
            self.map.update(s.selected, s.results, [p.device for p in s.points], s.current, self.run_area, fibre,
                            qvals=q, qname=self.var("q_quantity").get())
        self.root.after(80, go)

    refresh_map = _refresh_map

    def pick_device(self, name: str) -> None:
        i = self.session.index_of(name)
        if i is not None:
            self.session.current = i
            self.update_ui()

    def _fibre_layout(self):
        s = self.session
        if s.fit is not None and self.last_pos is not None:
            return s.fit.transform.to_layout(self.last_pos)
        return None

    def open_layout(self) -> None:
        s = self.session
        if s.layout is None:
            return
        w = getattr(self, "layout_win", None)
        try:
            if w is not None and w.w.winfo_exists() and w.lay is s.layout:
                w.w.deiconify()
                w.w.lift()
                return
        except tk.TclError:
            pass
        self.layout_win = chip_layoutview.LayoutWindow(
            self.root, s.layout, state_fn=lambda: dict(fibre=self._fibre_layout(), current=self.session.current),
            on_pick=lambda i: self._map_click(i, False))

    def toggle_current(self) -> None:
        if self.session.current is not None:
            self.session.toggle([self.session.current])
            self._save_profile()
            self.update_ui()

    def select_all(self) -> None:
        if self.session.layout:
            self.session.selected = set(range(len(self.session.layout.devices)))
            self._save_profile()
            self.update_ui()

    def select_none(self) -> None:
        self.session.selected = set()
        self._save_profile()
        self.update_ui()

    def select_row(self) -> None:
        self.session.toggle(self.session.row_of_current())
        self._save_profile()
        self.update_ui()

    def select_column(self) -> None:
        self.session.toggle(self.session.column_of_current())
        self._save_profile()
        self.update_ui()

    # ========================================================= calibration ==
    def _z_um(self, text: str):
        t = text.strip().replace(",", ".")
        if not t:
            return None
        try:
            v = float(t)
        except ValueError:
            raise ValueError(f"Fibre height '{text}' is not a number (leave it empty if you have none)") from None
        return v * (1000.0 if self.var("z_unit").get() == "mm" else 1.0)

    def _z_text(self, z) -> str:
        if z is None:
            return ""
        return f"{z / 1000:.4f} mm" if self.var("z_unit").get() == "mm" else f"{z:.1f} µm"

    def _up(self) -> float:
        return 1.0 if self.var("z_up").get() == "higher" else -1.0

    def on_add_point(self) -> None:
        s = self.session
        d = s.current_device
        if d is None or self.axes is None or self.busy:
            return
        try:
            z = self._z_um(self.z_entry.get())
        except ValueError as e:
            return self.fail(e)
        axes = self.axes

        def work():
            return (axes["X"].position_um(), axes["Y"].position_um()), all(ax.homed for ax in axes.values())

        def done(res, exc):
            if exc is not None:
                return
            pos, homed = res
            far = s.far_from_prediction(d.name, pos)
            if far is not None and not messagebox.askyesno(
                    "Far from where the calibration expects it",
                    f"The stage is {far:,.0f} µm from where the calibration so far expects {d.name}.\n\n"
                    f"A neighbouring device is 250-1000 µm away: is the fibre really on {d.name}?\n\n"
                    "Yes: add it anyway (the fit will show whether it agrees).  No: nothing is added.", parent=self.root):
                return
            replaced = s.add_point(d.name, pos, z, homed)
            self.z_entry.set("")
            self.log(f"Calibration point {d.name} {'replaced' if replaced else 'added'}: X {pos[0]:.2f}, Y {pos[1]:.2f} µm"
                     + (f", height {self._z_text(z)}" if z is not None else "")
                     + ("" if homed else " (motors not homed: kept only until they are reconnected or homed)"))
            self._after_cal_change()
        self.run_job("read", work, done)

    def _after_cal_change(self) -> None:
        msg = self.session.refit()
        if msg:
            self.log(msg[0].upper() + msg[1:], "ok")
        if self.session.fit is not None:
            self.settings["mirrored"] = "yes" if self.session.mirrored else "no"
        self._save_profile()
        self.update_ui()

    def _edit_height(self, _ev=None) -> None:
        sel = self.cal_tree.selection()
        if not sel or self.busy:
            return
        p = next((p for p in self.session.points if p.device == sel[0]), None)
        if p is None:
            return
        cur = "" if p.z is None else (f"{p.z / 1000:.4f}" if self.var("z_unit").get() == "mm" else f"{p.z:.1f}")
        t = simpledialog.askstring("Fibre height", f"Fibre height reading at {p.device} ({self.var('z_unit').get()}; "
                                                   "empty = none):", initialvalue=cur, parent=self.root)
        if t is None:
            return
        try:
            self.session.set_height(p.device, self._z_um(t))
        except ValueError as e:
            return self.fail(e)
        self._after_cal_change()

    def on_remove(self) -> None:
        sel = list(self.cal_tree.selection())
        if not sel:
            self.log("Pick the calibration point(s) to remove in the list first")
            return
        self.session.remove_points(sel)
        self.log(f"Calibration point(s) {', '.join(sel)} removed")
        self._after_cal_change()

    def on_clear(self) -> None:
        if self.session.points and messagebox.askyesno("Clear the calibration", "Remove all calibration points?",
                                                       parent=self.root):
            self.session.clear_points()
            self.log("Calibration cleared")
            self._after_cal_change()

    # =============================================================== go to ==
    def on_goto(self) -> None:
        s = self.session
        d = s.current_device
        if d is None or s.fit is None or self.axes is None or self.busy:
            return
        try:
            margin = self.num("margin_um", "Margin", 100.0, 2000.0)
            speed, accel = self._motion()
        except ValueError as e:
            return self.fail(e)
        target = s.predict(s.current)
        tr = s.fit.transform
        here = self.last_pos
        if here is not None:
            dist = math.hypot(target[0] - here[0], target[1] - here[1])
            if dist > GOTO_CONFIRM_UM:
                msg = (f"Move {dist:,.0f} µm to {d.name} (X {target[0]:,.1f}, Y {target[1]:,.1f} µm)?\n\n"
                       "The fibre stays at its height: it must clear the chip all the way.")
                hz = s.height_change(here, d.ref, self._up())
                if hz is not None:
                    msg += f"\n\nTilt map: {d.name} is about {abs(hz):.0f} µm {'HIGHER' if hz > 0 else 'lower'} than where the fibre is now."
                if not messagebox.askokcancel("Go to", msg, parent=self.root):
                    return
        axes, then_opt = self.axes, self.var("goto_then_opt").get()

        def work():
            for ax in axes.values():
                ax.set_motion(speed, accel)
            frm = (axes["X"].position_um(), axes["Y"].position_um())
            area = g.area_around([tr.to_layout(frm), d.ref], margin)
            steps = g.plan_path(tr, area, frm, target)
            try:
                for order, point in steps:
                    for axn in order:
                        t = point[0] if axn == "X" else point[1]
                        if abs(t - axes[axn].position_um()) > 0.01:
                            axes[axn].move_to_um(t, self.abort)
            finally:
                self._push_positions(axes)
            self.log(f"At {d.name} (X {target[0]:.2f}, Y {target[1]:.2f} µm)")

        def done(_r, exc):
            if exc is None and then_opt:
                self.root.after(10, self.on_optimize)
        self.run_job("move", work, done)

    # ================================================================= run ==
    def _row_config(self, plan) -> "ln_row.RowConfig":
        begin = self.num("scan_begin_nm", "Scan start", hw.CTL_MIN_NM, hw.CTL_MAX_NM)
        end = self.num("scan_end_nm", "Scan end", hw.CTL_MIN_NM, hw.CTL_MAX_NM)
        if end <= begin:
            raise ValueError("Scan end must be larger than scan start")
        folder = self.var("save_dir").get().strip()
        if not folder:
            raise ValueError("Choose a folder to save the scans in (step 3)")
        cfg = ln_row.RowConfig(
            names=plan.names, step_um=1.0, axis="X", sign=1, save_dir=Path(folder),
            scan_begin_nm=begin, scan_end_nm=end,
            scan_speed_nm_s=self.num("scan_speed_nm_s", "Scan speed", 0.001, 1000),
            damaged_below_w=self.num("damaged_nw", "Damaged below", 1.0, 1e6) * 1e-9,
            bias_channel=self.var("bias_ch").get(),
            bias_limit_a=self.num("bias_limit_a", "Bias current limit", 0.01, hw.SUPPLY_MAX_A),
            bias_from_v=self.num("bias_from", "Bias from", 0.0, hw.SUPPLY_MAX_V),
            bias_to_v=self.num("bias_to", "Bias to", 0.0, hw.SUPPLY_MAX_V),
            bias_step_v=self.num("bias_step", "Bias step", 0.01, 1.0),
            bias_settle_s=self.num("bias_settle", "Bias wait", 0.0, 60.0),
            skip_if_out_of_range=self.var("skip_oor").get(), bias_target=self.var("bias_target").get(),
            save_detectors=hw.SAVE_DETECTORS[self.var("scan_save_dets").get()], overlap_save=self.var("overlap").get(),
            targets=plan.targets, layout_xy=plan.layout_xy, seed_offsets=plan.seeds, summary_prefix="chip")
        if cfg.by_voltage:
            cfg.target_detector = int(self.var("target_det").get())
            cfg.target_lo_v = self.num("target_lo_v", "Target voltage (low)", 0.0, 100.0)
            cfg.target_hi_v = self.num("target_hi_v", "Target voltage (high)", 0.0, 100.0)
        else:
            cfg.target_lo_w = self.num("target_lo_uw", "Target power (low)", 0.001, 1e4) * 1e-6
            cfg.target_hi_w = self.num("target_hi_uw", "Target power (high)", 0.001, 1e4) * 1e-6
        cfg.check()
        return cfg

    def _prefix(self) -> str:
        pre = self.var("prefix").get().strip()
        if pre and not PREFIX_RE.match(pre):
            raise ValueError("File name prefix: use letters, digits, - or _")
        return pre

    def on_run(self) -> None:
        s = self.session
        if self.busy or None in (self.axes, self.monitor, self.scanner, self.supply) or self.last_pos is None:
            return
        try:
            plan = s.plan_run(self._prefix(), self.num("margin_um", "Margin", 100.0, 2000.0), self.last_pos,
                              self.var("snake").get(), self.var("group_cabling").get())
            cfg = self._row_config(plan)
            cfg.sample_info = s.sample_info(plan)
            ocfg = self._opt_config()
            speed, accel = self._motion()
        except ValueError as e:
            return self.fail(e)
        existing = [n for n in plan.names if (cfg.save_dir / f"{n}.csv").exists()]
        if existing and not messagebox.askyesno(
                "Files already exist", f"{', '.join(n + '.csv' for n in existing[:12])}"
                                       f"{' ...' if len(existing) > 12 else ''} already exist in the folder.\n\n"
                                       "Overwrite them? (No: change the prefix or the folder in step 3)", parent=self.root):
            return
        htxt, hwarn = s.height_report(plan.devices, plan.area, self._up(), self._z_text)
        fit_w = ("\n\nCalibration warnings: " + "; ".join(s.fit.warnings) + ".") if s.fit.warnings else ""
        self.run_area = plan.area
        self._refresh_map()
        msg = (f"Scan {len(plan.devices)} devices, in this order:\n{' '.join(d.name for d in plan.devices)}\n\n"
               f"Each: move, optimize, bias, scan, save as {plan.names[0]}.csv ... in {cfg.save_dir}. Moves stay inside "
               f"the dashed area on the map.\n\n{self._cabling_text(plan)}\n\n{htxt}{fit_w}\n\nStart?")
        if not messagebox.askokcancel("Run", msg, icon="warning" if hwarn else "question", parent=self.root):
            self.run_area = None
            self._refresh_map()
            return
        self._start_run(plan, cfg, ocfg, speed, accel)

    def _cabling_text(self, plan) -> str:
        """Run confirmation: where the output cables go, and when the run will pause to move them."""
        cab = plan.cabling
        unknown = [d.name for d in plan.devices if d.outputs is None]
        if not any(cab):
            txt = "Output cables: every device is measured on fibre 3 (2-grating devices)."
        else:
            txt = f"Output cables: put them on {g.fibres_text(cab[0])} to start."
            for i in self.session.cable_changes(plan.devices, cab):
                txt += (f" Before {plan.devices[i].name} the run pauses and asks you to move them to "
                        f"{g.fibres_text(cab[i])}.")
        if unknown:
            txt += (f"\nRings not found for {', '.join(unknown[:6])}{' ...' if len(unknown) > 6 else ''}: their "
                    "output fibres are not known, so check them yourself.")
        return txt

    def _ask_cables(self, plan, i: int) -> None:
        """Worker thread, before device i of a run: if it needs the output cables moved, ask (and wait)."""
        if i == 0 or plan.cabling[i] == plan.cabling[i - 1] or not plan.cabling[i]:
            return
        old, new, dev = plan.cabling[i - 1], plan.cabling[i], plan.devices[i]
        rest = sum(1 for c in plan.cabling[i:] if c == new)
        self.log(f"Run: waiting for the output cables to be moved from {g.fibres_text(old)} to {g.fibres_text(new)} "
                 f"(next: {dev.name}, {dev.kind_text()})", "warn")
        ev, ans = threading.Event(), {}

        def ask():
            self.run_status.set(f"Waiting for you: move the output cables to {g.fibres_text(new)}")
            try:
                self.root.deiconify()
                self.root.lift()
                self.root.bell()
            except tk.TclError:
                pass
            ans["ok"] = messagebox.askokcancel(
                "Move the output cables",
                f"The next {rest} device{'s' if rest != 1 else ''} (from {dev.name}: {dev.parity} number of rings) "
                f"are measured on {g.fibres_text(new)}.\n\nMove the output cables from {g.fibres_text(old)} to "
                f"{g.fibres_text(new)} (the input stays on fibre 2), then press OK.\n\nThe bias is at 0 V. Cancel "
                "stops the run; the scans done so far are kept.", parent=self.root)
            ev.set()
        self.post(ask)
        while not ev.wait(0.1):
            if self.abort.is_set():
                raise hw.Aborted("run stopped while waiting for the cables")
        if not ans.get("ok"):
            raise hw.Aborted("run stopped at the cable change")
        self.cables_on = new
        self.log(f"Run: output cables now on {g.fibres_text(new)}; carrying on with {dev.name}", "ok")

    def _start_run(self, plan, cfg, ocfg, speed, accel) -> None:
        s = self.session
        axes, monitor, supply, scanner = self.axes, self.monitor, self.supply, self.scanner
        names = plan.names
        self.run_map = dict(zip(names, (d.name for d in plan.devices)))
        for d in plan.devices:
            s.results.pop(d.name, None)
        self.res_tree.delete(*self.res_tree.get_children())
        self.qpage.run_starting(names, [d.name for d in plan.devices])
        for i, n in enumerate(names):
            self.res_tree.insert("", "end", iid=str(i), values=(n, "waiting", "", "", "", "", ""))
        self.run_bar["value"] = 0.0
        self.run_status.set(f"Starting: {len(names)} devices")
        self.steps.select(self.page_run)
        self.run_info = (time.monotonic(), len(names))
        self.cables_on = plan.cabling[0] if plan.cabling else None
        tr, area = plan.transform, plan.area
        self._save_settings()

        def status(i: int, frac: float, text: str) -> None:
            def apply():
                t0, n = self.run_info or (time.monotonic(), len(names))
                done_frac = (i + min(max(frac, 0.0), 1.0)) / n
                self.run_bar["value"] = done_frac
                left = ""
                el = time.monotonic() - t0
                if done_frac > 0.05 and el > 20:
                    rem = el / done_frac - el
                    left = f"   (about {rem / 60:.0f} min left)" if rem >= 90 else f"   (about {rem:.0f} s left)"
                self.run_status.set(f"Device {i + 1} of {n}:  {text}{left}")
            self.post(apply)

        def on_result(r) -> None:
            bad = r.status in ("damaged", "not optimized", "error", "stopped") or r.status.startswith("not scanned")
            tag = ("bad" if bad else "warn" if (r.note and r.scanned) else
                   "run" if r.status == "running" or r.status.startswith("saving") else "ok")

            def target(w, v):
                return f"{v:.3f} V" if v is not None else short_power(w)
            vals = (r.name, r.status, short_power(r.opt_w), f"{r.bias_v:.2f} V" if r.bias_v is not None else "",
                    target(r.biased_w, r.biased_det_v), target(r.after_w, r.after_det_v),
                    (r.file + (f"  ({r.note})" if r.note else "")) if r.file else r.note)
            dev = self.run_map.get(r.name)
            st = short_status(r.status)

            if dev and (r.status in ("damaged", "not optimized", "error", "stopped")
                        or r.status.startswith("not scanned")):
                self.qpage.not_scanned(r.name, dev, r.status + (f": {r.note}" if r.note else ""))

            def apply():
                if self.res_tree.exists(str(r.index)):
                    self.res_tree.item(str(r.index), values=vals, tags=(tag,))
                    if r.status == "running":
                        self.res_tree.see(str(r.index))
                if dev:
                    if st == "waiting":
                        s.results.pop(dev, None)
                    else:
                        s.results[dev] = st
                    self._refresh_map()
                    if s.current_device is not None and s.current_device.name == dev:
                        self._show_device()
            self.post(apply)

        def work():
            for ax in axes.values():
                ax.set_motion(speed, accel)
            if cfg.by_voltage:
                v0 = scanner.read_detector_v(cfg.target_detector)
                self.log(f"Biasing to detector {cfg.target_detector} at {cfg.target_lo_v:.3f}-{cfg.target_hi_v:.3f} V "
                         f"(it reads {v0:.3f} V now)")
            io = ln_row.RowIO(axes=axes, supply=supply, scanner=scanner, read_power=monitor.read_now,
                              read_detector=scanner.read_detector_v, pause_monitor=monitor.pause,
                              resume_monitor=monitor.resume, make_opt_config=lambda: copy.copy(ocfg), log=self.log,
                              status=status, on_result=on_result, push_positions=lambda: self._push_positions(axes),
                              abort=self.abort, on_scan_saved=self._scan_saved,
                              on_optimized=lambda r, res: self.post(lambda: self._adopt_lash(res, ocfg)),
                              plan_path=lambda frm, to: g.plan_path(tr, area, frm, to),
                              before_sample=lambda i, r: self._ask_cables(plan, i))
            runner = ln_row.RowRunner(cfg, io)
            self._runner = runner
            runner.run()
            return runner

        def done(_r, exc):
            runner = getattr(self, "_runner", None)
            counts = ", ".join(f"{v} {k}" for k, v in runner.counts().items() if k != "waiting") if runner else ""
            summary = f"  Summary: {runner.summary_path.name}" if runner and runner.summary_path else ""
            if exc is None:
                self.run_bar["value"] = 1.0
                self.run_status.set(f"Done: {counts}.{summary}")
                self.log(f"Run done: {counts}", "ok")
            elif isinstance(exc, hw.Aborted):
                self.run_status.set(f"Stopped ({counts}); bias back to 0 V; scans already recorded were saved.{summary}")
            else:
                self.run_status.set(f"Stopped by an error ({counts}): {exc}")
            self.run_area, self.run_map, self.run_info = None, {}, None
            if self.supply_mon:
                self.supply_mon.refresh()                # show the bias back at 0 V right away
            self._save_profile()
            self._refresh_map()

        self._runner = None
        self.run_job("row", work, done)

    def _res_pick(self, _ev=None) -> None:
        sel = self.res_tree.selection()
        if not sel:
            return
        name = self.res_tree.item(sel[0], "values")[0]
        pre = self.var("prefix").get().strip()
        dev = name[len(pre):] if pre and name.startswith(pre) else name
        i = self.session.index_of(dev)
        if i is not None:
            self.session.current = i
            self.update_ui()

    # ------------------------------------------------------- scans / viewer --
    def _det_names(self) -> dict:
        return {1: self.var("det1_name").get(), 2: self.var("det2_name").get()}

    def _scan_saved(self, r, path, res) -> None:
        """Worker thread: a scan was saved; fit its Q factors, plot it and keep it for the viewer."""
        self.last_scan = (res, r.name)
        self.qpage.scan_saved(r.name, self.run_map.get(r.name, ""), path)
        try:
            import numpy as np
            x = np.asarray(res.wavelength_nm, dtype=np.float64)
            nb = 1200
            m = (x.size // nb) * nb
            if m < nb:
                return
            env = []
            for vals in (res.ch1_v, res.ch2_v):
                if vals is None:
                    env.append(None)
                    continue
                b = np.asarray(vals[:m], dtype=np.float64).reshape(nb, -1)
                env.append((b.min(axis=1), b.max(axis=1)))
            xb = x[:m].reshape(nb, -1).mean(axis=1)
        except Exception as e:                           # noqa: BLE001
            self.log(f"(could not plot the scan: {e})", "dim")
            return
        self.post(lambda: self._draw_scan_plot((r.name, xb, env)))

    def _draw_scan_plot(self, data) -> None:
        if self.scan_plot is None:
            return
        fig, ax1, ax2, canvas = self.scan_plot
        cols = {1: ln_scanview.COLORS[1], 2: ln_scanview.COLORS[2]}
        for k, ax in ((1, ax1), (2, ax2)):
            ax.clear()
            ax.tick_params(labelsize=7, colors=cols[k], axis="y")
            ax.tick_params(labelsize=7, axis="x")
            ax.set_ylabel(f"det. {k} (V)", fontsize=7, color=cols[k])
        ax2.yaxis.set_label_position("right")
        ax1.grid(True, alpha=0.3)
        if data is None:
            ax1.set_title("Last scan (both detectors) appears here", fontsize=8, color=GREY)
        else:
            name, xb, env = data
            parts = []
            for k, ax in ((1, ax1), (2, ax2)):
                e = env[k - 1]
                if e is None:
                    parts.append(f"detector {k} not saved")
                    continue
                ax.fill_between(xb, e[0], e[1], color=cols[k], linewidth=0.6, alpha=0.85)
                parts.append(hw.detector_label(k, self._det_names()) + (" blue" if k == 1 else " red"))
            ax1.set_title(f"Last scan {name}:  " + ";  ".join(parts), fontsize=8)
        ax1.set_xlabel("wavelength (nm)", fontsize=7, labelpad=1)
        canvas.draw_idle()

    def on_view_scan(self) -> None:
        if self.last_scan is None:
            messagebox.showinfo("Viewer", "No scan yet in this session. Use 'Open a saved scan...'.", parent=self.root)
            return
        res, name = self.last_scan
        try:
            ln_scanview.ScanViewer(self.root, ln_scanview.ViewData.from_result(res, name), self._det_names())
        except Exception as e:                           # noqa: BLE001
            self.log(f"ERROR: could not open the viewer ({e})", "err")

    def on_view_file(self) -> None:
        path = filedialog.askopenfilename(parent=self.root, title="Open a saved scan",
                                          initialdir=self.var("save_dir").get() or str(HERE),
                                          filetypes=[("Scan files", "*.csv"), ("All files", "*.*")])
        if not path:
            return
        path, names = Path(path), self._det_names()
        self.log(f"Viewer: reading {path.name} ...")

        def load():
            try:
                data = ln_scanview.ViewData.from_file(path)
            except Exception as e:                       # noqa: BLE001
                self.log(f"ERROR: could not read {path.name} as a scan file ({e})", "err")
                return
            self.post(lambda: ln_scanview.ScanViewer(self.root, data, names))
        threading.Thread(target=load, daemon=True).start()

    def on_open_folder(self) -> None:
        folder = Path(self.var("save_dir").get().strip() or HERE)
        if not folder.exists():
            self.log(f"{folder} does not exist yet (it is created by the first saved scan)")
            return
        try:
            if sys.platform == "win32":
                os.startfile(str(folder))                # noqa: S606 - opens Explorer
            else:
                self.log(f"Scans folder: {folder}")
        except OSError as e:
            self.log(f"Could not open {folder} ({e})", "err")

    def on_browse(self) -> None:
        d = filedialog.askdirectory(parent=self.root, initialdir=self.var("save_dir").get() or str(HERE),
                                    title="Folder for the scans")
        if d:
            self.var("save_dir").set(d)

    # ============================================================ settings ==
    def open_settings(self) -> None:
        SettingsDialog(self)

    # ============================================================ update ==
    def update_ui(self) -> None:
        s = self.session
        idle = self.busy is None
        running = self.busy == "row"
        lay = s.layout is not None
        st = lambda ok: "normal" if ok else "disabled"
        conn = {"motors": self.axes is not None, "meter": self.meter is not None,
                "laser": self.scanner is not None, "supply": self.supply is not None}
        for key, (led, b) in self.conn.items():
            set_opts(b, text="Disconnect" if conn[key] else "Connect", state=st(idle))
        set_opts(self.btn_all, state=st(idle and not all(conn.values())))
        set_opts(self.btn_home, state=st(idle and conn["motors"]))
        set_opts(self.btn_settings, state=st(idle))
        set_opts(self.btn_stop, state=st(self.busy in ("move", "home", "optimize", "row")))
        set_opts(self.btn_bias_off, state=st(conn["supply"]))
        for b in self.arrows.values():
            set_opts(b, state=st(idle and conn["motors"]))
        set_opts(self.btn_opt, state=st(idle and conn["motors"] and conn["meter"]))
        d = s.current_device
        set_opts(self.btn_goto, state=st(idle and conn["motors"] and d is not None and s.fit is not None))
        set_opts(self.btn_inscan, state=st(d is not None and not running),
                                  text=("Remove from scan" if s.current in s.selected else "Add to scan"))
        set_opts(self.btn_add, state=st(idle and conn["motors"] and d is not None),
                               text=f"Add {d.name} as calibration point" if d else "Add as calibration point")
        set_opts(self.btn_remove, state=st(idle and bool(s.points)))
        set_opts(self.btn_clear, state=st(idle and bool(s.points)))
        set_opts(self.btn_load, state=st(not running and not self._loading))
        set_opts(self.btn_layout, state=st(lay))
        set_opts(self.btn_rename, state=st(lay and not running))
        set_opts(self.layer_box, state="readonly" if lay and not running else "disabled")
        for b in self.sel_btns:
            set_opts(b, state=st(lay and not running))
        volt = self.var("bias_target").get() == "voltage"
        for w in self.w_tp:
            set_opts(w, state="disabled" if volt else "normal")
        for w in self.w_tv:
            set_opts(w, state="normal" if volt else "disabled")
        set_opts(self.w_tdet, state="readonly" if volt else "disabled")
        self._show_device()
        self._show_calibration()
        self._show_selection()
        ready = self._show_checklist(conn)
        self._fold_checks(ready)
        n = len(s.selected)
        set_opts(self.btn_run, state=st(idle and ready), text=f"Run {n} device{'s' if n != 1 else ''}" if n else "Run")
        set_opts(self.btn_run_stop, state=st(running))
        set_opts(self.btn_view, state=st(self.last_scan is not None))
        marks = {self.page_chip: ("1  Chip", lay), self.page_cal: ("2  Calibrate", s.fit is not None),
                 self.page_setup: ("3  Scan setup", n > 0 and bool(self.var("save_dir").get().strip())),
                 self.page_run: ("4  Run", False),
                 self.page_q: ("5  Q factors", any(i.state == "done" for i in self.qpage.fitter.items.values()))}
        for page, (text, ok) in marks.items():
            want = f"{text}  ✓" if ok else text
            if self.steps.tab(page, "text") != want:     # re-setting a tab title re-lays out every page (~100 ms)
                self.steps.tab(page, text=want)
        self._led_state = {k: ("pulse" if conn[k] and ((k == "motors" and self.busy in ("move", "home", "optimize", "row"))
                                                       or (k == "laser" and running)) else
                               (AMBER if k == "supply" and conn[k] and self.supply_trouble is not None else
                                GREEN if conn[k] else GREY)) for k in conn}
        self._show_steps()
        self.map_head.set(self._map_title())
        self._refresh_map()

    def _show_steps(self) -> None:
        """Step bar (active step, ticks) and the header line (chip, calibration, instruments)."""
        pages = [self.page_chip, self.page_cal, self.page_setup, self.page_run, self.page_q]
        try:
            cur = self.steps.index(self.steps.select())
        except tk.TclError:
            cur = 0
        self.stepper.set(cur, ["✓" in self.steps.tab(p, "text") for p in pages])
        s = self.session
        if s.layout is None:
            sub = "No chip loaded"
        else:
            sub = f"{s.layout.path.name}  ·  {len(s.layout.devices)} devices"
            sub += (f"  ·  calibrated on {len(s.fit.residuals)} devices" if s.fit is not None else "  ·  not calibrated")
            if s.selected:
                sub += f"  ·  {len(s.selected)} selected"
        names = {"motors": "Motors", "meter": "Power meter", "laser": "Laser", "supply": "Bias"}
        st = getattr(self, "_led_state", {})
        pills = [(names[k], AMBER if st.get(k) == "pulse" else st.get(k, GREY), "pill") for k in names]
        if self.busy == "row":
            pills.append(("RUNNING", None, "badge"))
        if self.sim:
            pills.append(("SIMULATION", None, "badge"))
        self.header.set(sub, pills)

    def _animate(self) -> None:
        """Busy instruments' dots pulse (amber, breathing)."""
        try:
            ph = 0.5 + 0.5 * math.sin(time.monotonic() * 5.0)
            for key, (led, _b) in self.conn.items():
                state = getattr(self, "_led_state", {}).get(key, GREY)
                self._set_led(led, T.mix(AMBER, "#ffe2a8", ph) if state == "pulse" else state)
            self.root.after(70, self._animate)
        except tk.TclError:
            pass

    def _show_device(self) -> None:
        s = self.session
        d = s.current_device
        self._draw_badge(d)
        if d is None:
            self.dev_name.set("-")
            self.dev_text.set("Click a device on the map to pick it. Ctrl-click (or double-click) adds it to the scan "
                              "or removes it." if s.layout else "Load the chip's GDS file (step 1 on the right).")
            return
        self.dev_name.set(d.name)
        txt = (f"Row {s.layout.row_names[d.line]}, {ordinal(d.col + 1)} from the left;  {d.kind_text()}.\n"
               f"Input: grating {d.input_grating} (fibre 2), at layout ({d.ref[0]:.0f}, {d.ref[1]:.0f}) µm.   "
               f"Measure on: {g.fibres_text(d.outputs)}.")
        p = s.predict(s.current)
        txt += (f"\nStage position: X {p[0]:,.1f}  Y {p[1]:,.1f} µm (from the calibration)." if p else
                "\nStage position: calibrate the chip first (step 2).")
        if s.current in s.selected:
            txt += "  In the scan."
        res = s.results.get(d.name)
        if res:
            txt += f"  Last run: {res}."
        self.dev_text.set(txt)

    def _show_calibration(self) -> None:
        s = self.session
        self.cal_tree.delete(*self.cal_tree.get_children())
        res = s.residuals()
        for p in s.points:
            r = res.get(p.device)
            self.cal_tree.insert("", "end", iid=p.device,
                                 tags=("bad",) if r is not None and r > g.WARN_RESIDUAL_UM else (),
                                 values=(p.device, f"{p.stage[0]:,.2f}", f"{p.stage[1]:,.2f}", self._z_text(p.z),
                                         "" if r is None else f"{r:.1f} µm"))
        style = ""
        if s.layout is None:
            txt = "Load the chip first (step 1)."
        elif s.fit_error:
            txt, style = s.fit_error, "Bad.TLabel"
        elif s.fit is None:
            n = len(s.points)
            txt = (f"Not calibrated yet ({n} point{'s' if n != 1 else ''}). " +
                   ("The stage directions are known from an earlier chip, so 2 devices are enough."
                    if s.mirrored is not None else "The first time: 3 devices not in one row."))
        else:
            f = s.fit
            tr = f.transform
            txt = (f"✓ Calibrated on {len(f.residuals)} devices ({s.points[-1].when}): {tr.axes_text()}; "
                   f"turned {tr.angle_deg:+.2f}°, scale {tr.scale:.4f}; points off the fit by up to {f.worst:.1f} µm.")
            style = "Ok.TLabel"
            for n in f.notes:
                txt += f"\nNote: {n}."
            for w in f.warnings:
                txt += f"\nWARNING: {w}."
                style = "Warn.TLabel"
        if s.layout is not None and s.plane is not None:
            txt += "\n" + s.tilt_text()
        elif s.fit is not None:
            txt += (f"\nNo tilt check yet: fibre heights at {s.heights_entered()} of the 3 devices it needs (optional; "
                    "with them the chip's tilt is checked before every run).")
        self.fit_text.set(txt)
        self.fit_label.configure(style=style or "TLabel")

    def _show_selection(self) -> None:
        s = self.session
        if s.layout is None:
            self.sel_text.set("Load the chip first (step 1).")
            self.file_preview.set("")
            return
        order, cab = s.run_cabling(self.var("snake").get(), self.var("group_cabling").get())
        if not order:
            self.sel_text.set("No devices selected. Use the buttons, or Ctrl-click devices on the map.")
        else:
            parts, start = [], 0
            for i in s.cable_changes(order, cab) + [len(order)]:
                seg = order[start:i]
                parts.append(f"[cables on {g.fibres_text(cab[start])}]  " + "  ".join(d.name for d in seg)
                             if any(c for c in cab) else "  ".join(d.name for d in seg))
                start = i
            moves = len(s.cable_changes(order, cab))
            self.sel_text.set(f"{len(order)} selected, in run order"
                              + (f" ({moves} cable change{'s' if moves != 1 else ''})" if moves else "") + ":\n"
                              + "\n".join(parts))
        pre = self.var("prefix").get().strip()
        first = order[0].name if order else "C0"
        self.file_preview.set(f"files: {pre}{first}.csv, ...   ({SAVE_DET_TEXT.get(self.var('scan_save_dets').get(), '')})")

    def _toggle_checks(self) -> None:
        self._checks_open = not self._checks_open
        self.update_ui()

    def _fold_checks(self, ready: bool) -> None:
        """Checklist in full before a run; folded into one line while a run goes or once it has results."""
        foldable = self.busy == "row" or bool(self.res_tree.get_children())
        if not foldable:
            self.check_line.grid_remove()
            self.check_frame.grid()
            return
        todo = sum(1 for sym, *_ in self.check_rows[:5] if sym.get() != "✓")
        self.check_short.set("✓  Checks passed" if ready else f"✗  {todo} check{'s' if todo != 1 else ''} to do")
        self.check_line.grid(row=0, column=0, sticky="ew", pady=(0, 4))
        if self._checks_open:
            self.check_frame.grid()
            self.btn_checks.configure(text="Hide the checks")
        else:
            self.check_frame.grid_remove()
            self.btn_checks.configure(text="Show the checks")

    def _show_checklist(self, conn: dict) -> bool:
        s = self.session
        need = [n for n, k in (("motors", "motors"), ("power meter", "meter"), ("laser", "laser"),
                               ("bias supply", "supply")) if not conn[k]]
        rows = [
            (not need, "Instruments connected" if not need else "Connect the " + ", ".join(need) + " (top left)"),
            (s.layout is not None, f"Chip: {s.layout.path.name}" if s.layout else "Load the chip's GDS (step 1)"),
            (s.fit is not None, (f"Calibrated on {len(s.fit.residuals)} devices (off the fit by up to {s.fit.worst:.1f} µm)"
                                 if s.fit else "Calibrate (step 2)")),
            (bool(s.selected), f"{len(s.selected)} devices selected" if s.selected else "Pick the devices to scan (step 3)"),
            (bool(self.var("save_dir").get().strip()), f"Saving in {self.var('save_dir').get().strip()}"
             if self.var("save_dir").get().strip() else "Choose a folder (step 3)"),
        ]
        ready = all(ok for ok, _ in rows)
        tilt = ("warn", "No tilt check (no fibre heights): make sure the fibre is high enough for the whole run area"
                if s.plane is None else None)
        if s.plane is not None:
            tilt = ("ok", "Tilt known: the run confirmation says how high to set the fibre")
        order, cab = s.run_cabling(self.var("snake").get(), self.var("group_cabling").get())
        if not order or not any(cab):
            cable = ("info", "Output cables: fibre 3 for 2-grating devices; 1 + 3 (odd rings) or 3 + 4 (even rings) "
                             "for 4-grating devices")
        else:
            ch = s.cable_changes(order, cab)
            cable = ("info", f"Output cables on {g.fibres_text(cab[0])} to start (input on fibre 2)"
                     + (f"; the run pauses {'once' if len(ch) == 1 else f'{len(ch)} times'} to move them "
                        f"({', '.join(f'before {order[i].name}: {g.fibres_text(cab[i])}' for i in ch[:3])})"
                        if ch else ""))
        extra = [tilt, cable]
        for i, (sym, txt, a, b) in enumerate(self.check_rows):
            if i < len(rows):
                ok, t = rows[i]
                sym.set("✓" if ok else "✗")
                a.configure(style="Ok.TLabel" if ok else "Bad.TLabel")
                txt.set(t)
            else:
                kind, t = extra[i - len(rows)]
                sym.set({"ok": "✓", "info": "i"}.get(kind, "!"))
                a.configure(style={"ok": "Ok.TLabel", "info": "Info.TLabel"}.get(kind, "Warn.TLabel"))
                txt.set(t)
        return ready

    # ============================================================= closing ==
    def on_close(self) -> None:
        if self.busy == "row" and not messagebox.askyesno(
                "Run in progress", "A run is going. Stop it and close? (Scans already recorded are still saved.)",
                parent=self.root):
            return
        self.abort.set()
        t_end = time.monotonic() + 10.0
        while self.busy and time.monotonic() < t_end:
            self.root.update()
            time.sleep(0.02)
        if self._det_stop:
            self._det_stop.set()
        try:
            self.qpage.close()
        except Exception:                                # noqa: BLE001
            pass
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
        self._save_profile()
        self.root.destroy()


class SettingsDialog:
    """Optimizer, motion, power meter and detector names (things set once, not per run)."""
    FIELDS = (
        ("Optimizer", (("opt_half_width_um", "Scan half-width", "µm", 2.0, 25.0),
                       ("opt_spacing_um", "Point spacing", "µm", 0.1, 5.0),
                       ("opt_readings", "Readings per point (median)", "", 1, 50),
                       ("opt_max_move_um", "Largest single move", "µm", 0.1, 20.0),
                       ("opt_settle_s", "Settle time after a move", "s", 0.0, 5.0),
                       ("opt_lash_um", "Backlash allowance", "µm", 0.0, 24.0),
                       ("opt_accept_pct", "End within ... of the best power", "%", 0.5, 50.0))),
        ("Motion", (("speed_mm_s", "Speed", "mm/s", 0.005, hw.MOTOR_SPEED_LIMIT_MM_S),
                    ("accel_mm_s2", "Acceleration", "mm/s²", 0.01, hw.MOTOR_ACCEL_LIMIT_MM_S2))),
        ("Power meter", (("pm_wavelength_nm", "Wavelength", "nm", 400, 1700),
                         ("pm_averaging", "Averaging", "samples", 1, 3000))),
    )

    def __init__(self, app: App):
        self.app = app
        w = self.w = tk.Toplevel(app.root)
        w.title("Settings")
        w.transient(app.root)
        w.resizable(False, False)
        body = ttk.Frame(w, padding=14)
        body.pack(fill="both", expand=True)
        self.tmp = {}
        row = 0
        for title, fields in self.FIELDS:
            f = ttk.LabelFrame(body, text=title, padding=(10, 6))
            f.grid(row=row, column=0, sticky="ew", pady=(0, 8))
            for i, (key, label, unit, _lo, _hi) in enumerate(fields):
                ttk.Label(f, text=label).grid(row=i, column=0, sticky="w", pady=1)
                self.tmp[key] = tk.StringVar(value=str(app.var(key).get()))
                ttk.Entry(f, textvariable=self.tmp[key], width=8, justify="right").grid(row=i, column=1, padx=6)
                ttk.Label(f, text=unit).grid(row=i, column=2, sticky="w")
            if title == "Motion":
                self.inv = {k: tk.BooleanVar(value=bool(app.var(k).get())) for k in ("invert_x", "invert_y")}
                ttk.Checkbutton(f, text="Left / right arrows move X the other way", variable=self.inv["invert_x"]).grid(
                    row=len(fields), column=0, columnspan=3, sticky="w", pady=(4, 0))
                ttk.Checkbutton(f, text="Up / down arrows move Y the other way", variable=self.inv["invert_y"]).grid(
                    row=len(fields) + 1, column=0, columnspan=3, sticky="w")
            row += 1
        f = ttk.LabelFrame(body, text="Detector names (labels only, e.g. through / drop)", padding=(10, 6))
        f.grid(row=row, column=0, sticky="ew", pady=(0, 8))
        for i, k in enumerate((1, 2)):
            ttk.Label(f, text=f"Detector {k} (Fine In {k})").grid(row=i, column=0, sticky="w", pady=1)
            self.tmp[f"det{k}_name"] = tk.StringVar(value=app.var(f"det{k}_name").get())
            ttk.Entry(f, textvariable=self.tmp[f"det{k}_name"], width=14).grid(row=i, column=1, padx=6)
        bar = ttk.Frame(body)
        bar.grid(row=row + 1, column=0, sticky="e")
        ttk.Button(bar, text="Cancel", command=w.destroy).grid(row=0, column=0, padx=(0, 6))
        ttk.Button(bar, text="Save", style="Accent.TButton", command=self.save).grid(row=0, column=1)
        w.update_idletasks()                             # centre it over the main window
        r = app.root
        x = r.winfo_rootx() + (r.winfo_width() - w.winfo_reqwidth()) // 2
        y = r.winfo_rooty() + (r.winfo_height() - w.winfo_reqheight()) // 3
        w.geometry(f"+{max(x, 0)}+{max(y, 0)}")
        w.grab_set()

    def save(self) -> None:
        app = self.app
        try:
            for _title, fields in self.FIELDS:
                for key, label, _unit, lo, hi in fields:
                    t = self.tmp[key].get().replace(",", ".").strip()
                    try:
                        x = float(t)
                    except ValueError:
                        raise ValueError(f"{label}: '{t}' is not a number") from None
                    if not lo <= x <= hi:
                        raise ValueError(f"{label} must be between {lo:g} and {hi:g}")
        except ValueError as e:
            messagebox.showerror("Settings", str(e), parent=self.w)
            return
        old_pm = (app.var("pm_wavelength_nm").get(), app.var("pm_averaging").get())
        for key, var in self.tmp.items():
            app.var(key).set(var.get().strip())
        for key, var in self.inv.items():
            app.var(key).set(var.get())
        app._save_settings()
        self.w.destroy()
        app.log("Settings saved")
        new_pm = (app.var("pm_wavelength_nm").get(), app.var("pm_averaging").get())
        if app.meter is not None and new_pm != old_pm:
            meter = app.meter
            wl, avg = float(new_pm[0]), int(float(new_pm[1]))

            def work():
                try:
                    meter.set_wavelength_nm(wl)
                    meter.set_averaging(avg)
                    app.log(f"Power meter now: {meter.summary()}")
                except Exception as e:                   # noqa: BLE001
                    app.log(f"ERROR: {e}", "err")
            threading.Thread(target=work, daemon=True).start()


def main() -> None:
    ap = argparse.ArgumentParser(description="LN chip automation")
    ap.add_argument("--sim", action="store_true", help="simulate the instruments (no hardware)")
    args = ap.parse_args()
    root = tk.Tk()
    App(root, sim=args.sim)
    root.mainloop()


if __name__ == "__main__":
    main()
