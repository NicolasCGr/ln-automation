"""
Q factors of chip_auto.py: every device scan of a run is fitted as soon as it is saved, with ring_q's
fit_ring_Q (the same fit as the control panel's Q factor tab), in a separate process so the run carries on.

Step "5 Q factors":
  * fit options (detector, fit window, MinDepth, StepWindow, ...), Refit all, Add scan files...
  * a chart comparing the devices: every resonance's Q (small dots), each device's best one (big dot),
    devices grouped by row and coloured by their rings (teal = odd, purple = even, grey = 2 gratings)
  * one line per device (best resonance: the highest Q loaded that is not suspect); open it for all its
    resonances; double-click (or "Fit details...") shows the fits
  * results also go into Q_results.csv / Q_summary.csv next to the scans (batch_fit_Q's two tables)
"""
from __future__ import annotations

import math
import multiprocessing
import queue
import statistics
import threading
import time
import tkinter as tk
import traceback
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from tkinter import filedialog, ttk
from typing import Callable, Dict, List, Optional

import chip_theme as T
import ring_q as rq

try:
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    from matplotlib.figure import Figure
    HAVE_MPL = True
except ImportError:
    HAVE_MPL = False

QUANTITIES = {"Q loaded": "Q_loaded", "Q intrinsic": "Q_intrinsic", "Q bus": "Q_bus"}
DEFAULTS = dict(q_det="1", q_wl_lo="1529.4", q_wl_hi="1530.5", q_dark_lo="1600", q_dark_hi="1630", q_mindepth="0.2",
                q_stepwindow="0.012", q_nummodes="", q_coupling="under", q_auto=True, q_tables=True,
                q_quantity="Q loaded")
PARITY_COLOR = {"odd": T.TEAL, "even": T.PURPLE}


def q5(q: Optional[float], err: Optional[float] = None) -> str:
    """2.996e5 ± 0.011e5 (one shared exponent)."""
    if q is None or not isinstance(q, (int, float)) or not math.isfinite(q):
        return "inf" if q == math.inf else ""
    e = int(math.floor(math.log10(abs(q)))) if q != 0 else 0
    s = f"{q / 10 ** e:.3f}e{e}"
    if err is not None and isinstance(err, (int, float)) and math.isfinite(err):
        s += f" ± {err / 10 ** e:.3f}e{e}"
    return s


def num(v, nd: int) -> str:
    return f"{v:.{nd}f}" if isinstance(v, (int, float)) and math.isfinite(v) else ""


@dataclass
class QItem:
    name: str                                   # scan name (file stem), e.g. T9_C0
    device: str = ""                            # device name on the chip, e.g. C0
    path: Optional[Path] = None
    state: str = "waiting"                      # waiting | queued | fitting | done | note
    note: str = ""
    entry: Optional[dict] = None                # fit_job's result (res, fits, info, error, why)
    gen: int = 0
    when: str = ""
    used: dict = field(default_factory=dict)

    @property
    def res(self) -> List[dict]:
        return (self.entry or {}).get("res") or [] if self.state == "done" else []

    def best(self) -> Optional[dict]:
        """The resonance that stands for the device: highest Q loaded among the fits that are not suspect."""
        res = self.res
        good = [r for r in res if not rq.suspect_reason(r)]
        pool = good or res
        return max(pool, key=lambda r: r["Q_loaded"] if math.isfinite(r["Q_loaded"]) else -1) if pool else None


class QFitter:
    """Fits scans one after the other in a worker process (falls back to a thread). Callbacks run on the Tk
    thread through `post`."""

    def __init__(self, post: Callable[[Callable[[], None]], None], log: Callable[..., None],
                 on_change: Callable[[QItem], None], err_file: Optional[Path] = None):
        self.post, self.log, self.on_change, self.err_file = post, log, on_change, err_file
        self.items: Dict[str, QItem] = {}
        self.jobs: queue.Queue = queue.Queue()
        self.pending = 0
        self.busy = ""
        self._pool: Optional[ProcessPoolExecutor] = None
        self._pool_failed = False
        self._closing = False
        self._warned: set = set()
        threading.Thread(target=self._loop, daemon=True).start()

    def item(self, name: str) -> QItem:
        it = self.items.get(name)
        if it is None:
            it = self.items[name] = QItem(name)
        return it

    def waiting(self, name: str, device: str) -> None:
        it = self.item(name)
        it.gen += 1
        it.device, it.state, it.entry, it.path, it.note = device, "waiting", None, None, ""
        self.on_change(it)

    def mark(self, name: str, device: str, note: str) -> None:
        it = self.item(name)
        if it.state in ("queued", "fitting", "done") and it.path is not None:
            return
        it.gen += 1
        it.device, it.state, it.note = device or it.device, "note", note
        self.on_change(it)

    def request(self, name: str, device: str, path: Path, wl, opts: dict, tables: bool) -> None:
        it = self.item(name)
        it.device, it.path = device or it.device, Path(path)
        it.gen += 1
        it.state, it.note = "queued", ""
        self.pending += 1
        self.on_change(it)
        self.jobs.put((name, it.gen, str(path), wl, opts, tables))

    def _fit(self, path: str, wl, opts: dict) -> dict:
        if not self._pool_failed:
            try:
                if self._pool is None:
                    self._pool = ProcessPoolExecutor(max_workers=1, mp_context=multiprocessing.get_context("spawn"))
                return self._pool.submit(rq.fit_job, path, wl, opts).result()
            except Exception as e:                              # noqa: BLE001 - BrokenProcessPool, OSError, ...
                if self._closing:
                    raise
                self._pool_failed = True
                self.log(f"Q fit: could not use a separate process ({e.__class__.__name__}: {e}); fitting in this "
                         "program instead (it may pause for a second per scan)", "warn")
                try:
                    if self._pool is not None:
                        self._pool.shutdown(wait=False, cancel_futures=True)
                except Exception:                               # noqa: BLE001
                    pass
                self._pool = None
        return rq.fit_job(path, wl, opts)

    def _loop(self) -> None:
        while not self._closing:
            try:
                job = self.jobs.get(timeout=0.5)
            except queue.Empty:
                continue
            if job is None:
                break
            name, gen, path, wl, opts, tables = job
            self.busy = name
            self.post(lambda n=name, g=gen: self._started(n, g))
            t0 = time.monotonic()
            try:
                entry = self._fit(path, wl, opts)
            except Exception as e:                              # noqa: BLE001
                if self._closing:
                    break
                entry = dict(res=[], fits=[], info={}, error=f"{e.__class__.__name__}: {e}")
                if self.err_file is not None:
                    try:
                        with open(self.err_file, "a", encoding="utf-8") as f:
                            f.write(traceback.format_exc())
                    except OSError:
                        pass
            entry["used"] = dict(wl=wl, opts=opts)
            res = entry.get("res") or []
            saved = ""
            if tables and not entry.get("error"):
                folder = Path(path).parent
                try:
                    rq.upsert_tables(folder, name, res)
                    saved = "; Q_results.csv updated"
                except (OSError, ValueError) as e:
                    if str(folder) not in self._warned:
                        self._warned.add(str(folder))
                        self.log(f"Q fit: could not update Q_results.csv / Q_summary.csv in {folder} ({e})", "err")
            dt = time.monotonic() - t0
            if entry.get("error"):
                self.log(f"Q fit: {name}: ERROR {entry['error']}", "err")
            elif res:
                bad = sum(1 for r in res if rq.suspect_reason(r))
                self.log(f"Q fit: {name}: " + ", ".join(f"{r['lambda0_nm']:.3f} nm Q_L {q5(r['Q_loaded'])}"
                                                        for r in res[:3]) + (" ..." if len(res) > 3 else "")
                         + (f" ({bad} suspect)" if bad else "") + f"  [{dt:.1f} s{saved}]")
            else:
                self.log(f"Q fit: {name}: no resonance found ({entry.get('why', '')})")
            self.post(lambda n=name, g=gen, e=entry: self._finished(n, g, e))
            self.busy = ""

    def _started(self, name: str, gen: int) -> None:
        self.pending = max(0, self.pending - 1)
        it = self.items.get(name)
        if it is not None and it.gen == gen:
            it.state = "fitting"
            self.on_change(it)

    def _finished(self, name: str, gen: int, entry: dict) -> None:
        it = self.items.get(name)
        if it is None or it.gen != gen:
            return
        it.entry, it.state, it.when, it.used = entry, "done", datetime.now().strftime("%H:%M:%S"), entry.get("used", {})
        self.on_change(it)

    def remove(self, name: str) -> None:
        self.items.pop(name, None)

    def close(self) -> None:
        self._closing = True
        self.jobs.put(None)
        if self._pool is not None:
            try:
                self._pool.shutdown(wait=False, cancel_futures=True)
            except Exception:                                   # noqa: BLE001
                pass


class QPage:
    """Step 5 of chip_auto: options, the comparison chart and the table. `app` gives var(), log(), post(),
    session (layout), pick(device name) and refresh_map()."""

    def __init__(self, parent: ttk.Frame, app):
        self.app = app
        self.p = parent
        self.fitter = QFitter(app.post, app.log, self._changed, getattr(app, "err_file", None))
        self.details: Optional["QDetails"] = None
        self._pending_draw = False
        self._build()

    # ------------------------------------------------------------------ UI --
    def _build(self) -> None:
        p, app = self.p, self.app
        V = app.var
        p.rowconfigure(3, weight=1)
        opt = ttk.Frame(p, style="Panel.TFrame", padding=(14, 10))
        opt.grid(row=0, column=0, sticky="ew")
        opt.columnconfigure(1, weight=1)
        ttk.Label(opt, text="Fit options", style="CardHead.TLabel").grid(row=0, column=0, sticky="w")
        self.opt_line = tk.StringVar()
        ttk.Label(opt, textvariable=self.opt_line, style="Hint.TLabel", wraplength=520, justify="left").grid(
            row=2, column=0, columnspan=3, sticky="w")
        self.btn_opts = ttk.Button(opt, text="Edit options", style="Ghost.TButton", command=self._toggle_opts)
        self.btn_opts.grid(row=0, column=2, sticky="e")
        top = self.opt_body = ttk.Frame(opt)
        top.grid(row=1, column=0, columnspan=3, sticky="w")
        E = lambda key, w=6: ttk.Entry(top, textvariable=V(key), width=w, justify="right")
        L = lambda text, **kw: ttk.Label(top, text=text, style=kw.pop("style", "Card.TLabel"), **kw)
        L("Detector").grid(row=1, column=0, sticky="w", pady=(6, 0))
        ttk.Combobox(top, textvariable=V("q_det"), values=("1", "2"), width=3, state="readonly").grid(
            row=1, column=1, sticky="w", padx=(6, 0), pady=(6, 0))
        L("Fit window").grid(row=1, column=2, sticky="e", padx=(14, 0), pady=(6, 0))
        E("q_wl_lo", 7).grid(row=1, column=3, padx=(6, 2), pady=(6, 0))
        L("to").grid(row=1, column=4, pady=(6, 0))
        E("q_wl_hi", 7).grid(row=1, column=5, padx=(2, 2), pady=(6, 0))
        L("nm").grid(row=1, column=6, sticky="w", pady=(6, 0))
        L("MinDepth").grid(row=2, column=0, sticky="w", pady=(6, 0))
        E("q_mindepth", 5).grid(row=2, column=1, sticky="w", padx=(6, 0), pady=(6, 0))
        L("StepWindow").grid(row=2, column=2, sticky="e", padx=(14, 0), pady=(6, 0))
        E("q_stepwindow", 7).grid(row=2, column=3, padx=(6, 2), pady=(6, 0))
        L("nm").grid(row=2, column=4, sticky="w", pady=(6, 0))
        L("Coupling").grid(row=2, column=5, sticky="e", padx=(8, 0), pady=(6, 0))
        ttk.Combobox(top, textvariable=V("q_coupling"), values=("under", "over"), width=6, state="readonly").grid(
            row=2, column=6, sticky="w", padx=(6, 0), pady=(6, 0))
        L("DarkRange").grid(row=3, column=0, sticky="w", pady=(6, 0))
        dr = ttk.Frame(top)
        dr.grid(row=3, column=1, columnspan=3, sticky="w", padx=(6, 0), pady=(6, 0))
        ttk.Entry(dr, textvariable=V("q_dark_lo"), width=6, justify="right").grid(row=0, column=0)
        ttk.Label(dr, text="to", style="Card.TLabel").grid(row=0, column=1, padx=4)
        ttk.Entry(dr, textvariable=V("q_dark_hi"), width=6, justify="right").grid(row=0, column=2)
        ttk.Label(dr, text="nm", style="Card.TLabel").grid(row=0, column=3, padx=(4, 0))
        L("NumModes").grid(row=3, column=4, columnspan=2, sticky="e", pady=(6, 0))
        E("q_nummodes", 4).grid(row=3, column=6, sticky="w", padx=(6, 0), pady=(6, 0))
        ck = ttk.Frame(top)
        ck.grid(row=4, column=0, columnspan=8, sticky="w", pady=(8, 0))
        ttk.Checkbutton(ck, text="Fit each scan as soon as it is saved", variable=V("q_auto")).grid(row=0, column=0)
        ttk.Checkbutton(ck, text="Write Q_results.csv next to the scans", variable=V("q_tables")).grid(
            row=0, column=1, padx=(14, 0))
        self._opts_open = False
        self.opt_body.grid_remove()
        for key in ("q_det", "q_wl_lo", "q_wl_hi", "q_mindepth", "q_stepwindow", "q_coupling", "q_auto"):
            V(key).trace_add("write", lambda *_: self._opt_summary())
        self._opt_summary()

        bar = ttk.Frame(p)
        bar.grid(row=1, column=0, sticky="ew", pady=(10, 0))
        bar.columnconfigure(5, weight=1)
        self.btn_refit = ttk.Button(bar, text="Refit all", style="Accent.TButton", command=self.refit_all)
        self.btn_refit.grid(row=0, column=0)
        ttk.Button(bar, text="Add scan files...", command=self.add_files).grid(row=0, column=1, padx=(6, 0))
        ttk.Button(bar, text="Fit details...", command=self.open_details).grid(row=0, column=2, padx=(6, 0))
        ttk.Button(bar, text="Clear", command=self.clear).grid(row=0, column=3, padx=(6, 0))
        self.status = tk.StringVar(value="No scans yet: they appear here as a run saves them.")
        ttk.Label(bar, textvariable=self.status, style="Hint.TLabel", wraplength=560).grid(
            row=1, column=0, columnspan=6, sticky="w", pady=(4, 0))

        chart = ttk.Frame(p, style="Panel.TFrame", padding=(12, 8))
        chart.grid(row=2, column=0, sticky="ew", pady=(10, 0))
        chart.columnconfigure(0, weight=1)
        hr = ttk.Frame(chart)
        hr.grid(row=0, column=0, sticky="ew")
        hr.columnconfigure(0, weight=1)
        ttk.Label(hr, text="Compare the devices", style="CardHead.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Combobox(hr, textvariable=V("q_quantity"), values=list(QUANTITIES), width=11, state="readonly").grid(
            row=0, column=1, sticky="e")
        V("q_quantity").trace_add("write", lambda *_: self.redraw())
        ttk.Checkbutton(hr, text="Colour the map by it", variable=V("q_map"),
                        command=self.app.refresh_map).grid(row=0, column=2, sticky="e", padx=(10, 0))
        self.fig = self.ax = self.canvas = None
        if HAVE_MPL:
            self.fig = Figure(figsize=(5.8, 2.0), dpi=96)
            self.fig.patch.set_facecolor(T.SURFACE)
            self.ax = self.fig.add_axes([0.105, 0.2, 0.875, 0.72])
            self.canvas = FigureCanvasTkAgg(self.fig, master=chart)
            w = self.canvas.get_tk_widget()
            w.configure(highlightthickness=0, bg=T.SURFACE)
            w.grid(row=1, column=0, sticky="ew", pady=(4, 0))
            self.canvas.mpl_connect("pick_event", self._chart_pick)
        else:
            ttk.Label(chart, text="Install matplotlib for the chart: py -3.12 -m pip install matplotlib",
                      style="CardHint.TLabel").grid(row=1, column=0, sticky="w")

        tf = ttk.Frame(p, style="Panel.TFrame", padding=(10, 8))
        tf.grid(row=3, column=0, sticky="nsew", pady=(10, 0))
        tf.columnconfigure(0, weight=1)
        tf.rowconfigure(0, weight=1)
        cols = (("rings", "Rings", 66), ("n", "Res.", 38), ("lam", "λ0 (nm)", 80), ("ql", "Q loaded", 124),
                ("qi", "Q intrinsic", 84), ("er", "ER dB", 48), ("note", "Note", 70))
        self.tree = ttk.Treeview(tf, columns=[c[0] for c in cols], height=7, selectmode="browse")
        self.tree.heading("#0", text="Device", anchor="w")
        self.tree.column("#0", width=74, minwidth=50, stretch=False)
        for key, text, wd in cols:
            self.tree.heading(key, text=text, anchor="w")
            self.tree.column(key, width=wd, minwidth=30, anchor="w", stretch=key in ("ql", "note"))
        for tag, col in (("warn", T.AMBER), ("err", T.RED), ("dim", T.MUTED), ("busy", T.ACCENT)):
            self.tree.tag_configure(tag, foreground=col)
        sb = ttk.Scrollbar(tf, command=self.tree.yview)
        self.tree.configure(yscrollcommand=sb.set)
        self.tree.grid(row=0, column=0, sticky="nsew")
        sb.grid(row=0, column=1, sticky="ns")
        self.tree.bind("<<TreeviewSelect>>", self._row_pick)
        self.tree.bind("<Double-1>", lambda e: self.open_details())
        self.redraw()

    def _toggle_opts(self) -> None:
        self._opts_open = not self._opts_open
        if self._opts_open:
            self.opt_body.grid()
            self.btn_opts.configure(text="Done")
        else:
            self.opt_body.grid_remove()
            self.btn_opts.configure(text="Edit options")
        self._opt_summary()

    def _opt_summary(self) -> None:
        V = self.app.var
        lo, hi = str(V("q_wl_lo").get()).strip(), str(V("q_wl_hi").get()).strip()
        win = f"{lo}-{hi} nm" if lo and hi else "whole scan"
        self.opt_line.set("" if self._opts_open else
                          f"detector {V('q_det').get()},  {win},  MinDepth {V('q_mindepth').get()},  StepWindow "
                          f"{V('q_stepwindow').get()} nm,  {V('q_coupling').get()}-coupled"
                          + ("" if V("q_auto").get() else ",  automatic fitting OFF"))

    # ------------------------------------------------------------ options --
    def options(self):
        V = self.app.var

        def val(key, what, allow_empty=False):
            t = str(V(key).get()).strip().replace(",", ".")
            if t == "" and allow_empty:
                return None
            try:
                return float(t)
            except ValueError:
                raise ValueError(f"Q fit, {what}: '{t}' is not a number") from None
        lo, hi = val("q_wl_lo", "fit window", True), val("q_wl_hi", "fit window", True)
        if (lo is None) != (hi is None):
            raise ValueError("Q fit window: fill in both ends, or leave both empty for the whole scan")
        if lo is not None and hi <= lo:
            raise ValueError("Q fit window: the second number must be larger")
        dlo, dhi = val("q_dark_lo", "DarkRange", True), val("q_dark_hi", "DarkRange", True)
        if (dlo is None) != (dhi is None):
            raise ValueError("DarkRange: fill in both ends, or leave both empty")
        nm = val("q_nummodes", "NumModes", True)
        if nm is not None and (nm < 1 or nm != int(nm)):
            raise ValueError("NumModes must be a whole number of at least 1 (or empty)")
        opts = dict(DarkRange=None if dlo is None else (dlo, dhi), SignalCol=1 + int(V("q_det").get() or 1),
                    MinDepth=val("q_mindepth", "MinDepth"), StepWindow=val("q_stepwindow", "StepWindow"),
                    NumModes=None if nm is None else int(nm), Coupling=V("q_coupling").get())
        return ([lo, hi] if lo is not None else [-math.inf, math.inf]), opts

    @staticmethod
    def signal_column(path: Path, col: int) -> int:
        """The chosen detector's column in this file (found by header: a file may hold one detector only)."""
        try:
            with open(path, "r", encoding="utf-8-sig", errors="replace") as f:
                heads = [h.strip().strip('"') for h in f.readline().strip().split(";") if h.strip()]
        except OSError:
            return col
        port = f"Fine In {col - 1}"
        if not any("fine in" in h.lower() for h in heads[1:]):
            return col
        for i, h in enumerate(heads[1:], start=2):
            if port.lower() in h.lower():
                return i
        raise ValueError(f"{port} (detector {col - 1}) was not saved in this file; choose the other detector")

    # ------------------------------------------------------------ public --
    def run_starting(self, names: List[str], devices: List[str]) -> None:
        """Tk thread: a run starts; its devices wait for their scans."""
        for n, d in zip(names, devices):
            self.fitter.waiting(n, d)

    def scan_saved(self, name: str, device: str, path: Path) -> None:
        """Any thread: a device scan was saved; fit it if automatic fitting is on."""
        def apply():
            if not self.app.var("q_auto").get():
                it = self.fitter.item(name)
                it.device, it.path = device, Path(path)
                self.fitter.mark(name, device, "saved, not fitted (automatic fitting is off: Refit all)")
                return
            self._request(name, device, Path(path))
        self.app.post(apply)

    def not_scanned(self, name: str, device: str, why: str) -> None:
        self.app.post(lambda: self.fitter.mark(name, device, why))

    def _request(self, name: str, device: str, path: Path) -> None:
        try:
            wl, opts = self.options()
            opts["SignalCol"] = self.signal_column(path, opts["SignalCol"])
        except ValueError as e:
            it = self.fitter.item(name)
            it.path = path
            self.fitter.mark(name, device, f"not fitted: {e}")
            self.app.log(f"Q fit: {name} not fitted ({e})", "err")
            return
        self.fitter.request(name, device, path, wl, opts, bool(self.app.var("q_tables").get()))

    def refit_all(self) -> None:
        for it in sorted(self.fitter.items.values(), key=lambda i: rq.natural_name_key(i.name)):
            if it.path is not None and it.path.exists():
                self._request(it.name, it.device, it.path)

    def add_files(self) -> None:
        files = filedialog.askopenfilenames(parent=self.p, title="Scan files to fit",
                                            initialdir=str(self.app.var("save_dir").get() or "."),
                                            filetypes=[("Scan files", "*.csv"), ("All files", "*.*")])
        for f in files:
            name = rq.scan_name(f)
            if name.lower().startswith(("chip_", "row_")) or name in ("Q_results", "Q_summary"):
                continue
            self._request(name, self.device_of(name), Path(f))

    def device_of(self, name: str) -> str:
        """Device name from a scan name: the longest device name the scan name ends with."""
        lay = self.app.session.layout
        if lay is None:
            return ""
        ends = [d.name for d in lay.devices if name.endswith(d.name)]
        return max(ends, key=len) if ends else ""

    def clear(self) -> None:
        for name, it in list(self.fitter.items.items()):
            if it.state not in ("queued", "fitting"):
                self.fitter.remove(name)
        self._fill_tree()
        self.redraw()
        self.app.refresh_map()

    def device_values(self) -> Dict[str, float]:
        """Device name -> the chosen quantity of its best resonance (for colouring the map)."""
        key = QUANTITIES.get(self.app.var("q_quantity").get(), "Q_loaded")
        out = {}
        for it in self.fitter.items.values():
            b = it.best()
            if b is not None and it.device and math.isfinite(b.get(key, math.nan)) and b[key] > 0:
                out[it.device] = b[key]
        return out

    def close(self) -> None:
        self.fitter.close()

    # ------------------------------------------------------------ display --
    def _changed(self, it: QItem) -> None:
        self._fill_one(it)
        n = len(self.fitter.items)
        done = sum(1 for i in self.fitter.items.values() if i.state == "done")
        busy = f";  fitting {self.fitter.busy}" if self.fitter.busy else ""
        wait = f", {self.fitter.pending} waiting" if self.fitter.pending else ""
        self.status.set(f"{n} scan{'s' if n != 1 else ''}, {done} fitted{busy}{wait}")
        if not self._pending_draw:
            self._pending_draw = True
            self.p.after(150, self._redraw_soon)
        if self.details is not None:
            self.details.changed(it)

    def _redraw_soon(self) -> None:
        self._pending_draw = False
        self.redraw()
        self.app.refresh_map()

    def _rings(self, device: str) -> str:
        lay = self.app.session.layout
        d = lay.by_name().get(device) if lay is not None else None
        if d is None:
            return ""
        return f"{d.rings} ({d.parity})" if d.rings else ("spiral" if len(d.tips) == 2 else "")

    def _fill_tree(self) -> None:
        self.tree.delete(*self.tree.get_children())
        for it in sorted(self.fitter.items.values(), key=lambda i: rq.natural_name_key(i.name)):
            self._fill_one(it)

    def _fill_one(self, it: QItem) -> None:
        t = self.tree
        iid = it.name
        if t.exists(iid):
            t.delete(iid)
        names = sorted(self.fitter.items, key=rq.natural_name_key)
        idx = names.index(it.name) if it.name in names else "end"
        label = it.device or it.name
        rings = self._rings(it.device)
        if it.state != "done":
            text = {"waiting": "waiting for its scan", "queued": "waiting to be fitted", "fitting": "fitting...",
                    "note": it.note}.get(it.state, "")
            t.insert("", idx, iid=iid, text=label, values=(rings, "", "", text, "", "", ""),
                     tags=("busy",) if it.state in ("queued", "fitting") else ("dim",))
            return
        e = it.entry or {}
        if e.get("error"):
            t.insert("", idx, iid=iid, text=label, values=(rings, "", "", "fit failed", "", "", e["error"][:60]),
                     tags=("err",))
            return
        res = it.res
        if not res:
            t.insert("", idx, iid=iid, text=label, values=(rings, "0", "", "no resonance", "", "", e.get("why", "")),
                     tags=("warn",))
            return
        b = it.best()
        sus = rq.suspect_reason(b)
        t.insert("", idx, iid=iid, text=label, open=False,
                 values=(rings, len(res), f"{b['lambda0_nm']:.4f}", q5(b["Q_loaded"], b.get("Q_loaded_err")),
                         q5(b["Q_intrinsic"]), num(b["ER_dB"], 1), "suspect" if sus else ""),
                 tags=("warn",) if sus else ())
        if len(res) > 1:
            for k, r in enumerate(sorted(res, key=lambda r: r["lambda0_nm"]), 1):
                s = rq.suspect_reason(r)
                t.insert(iid, "end", iid=f"{iid}|{k}", text=f"   #{k}",
                         values=("", "", f"{r['lambda0_nm']:.4f}", q5(r["Q_loaded"], r.get("Q_loaded_err")),
                                 q5(r["Q_intrinsic"]), num(r["ER_dB"], 1), "suspect" if s else ""),
                         tags=("warn",) if s else ())

    def redraw(self) -> None:
        if self.ax is None:
            return
        ax = self.ax
        ax.clear()
        qname = self.app.var("q_quantity").get()
        key = QUANTITIES.get(qname, "Q_loaded")
        lay = self.app.session.layout
        order = {d.name: k for k, d in enumerate(lay.devices)} if lay is not None else {}
        items = [it for it in self.fitter.items.values() if it.res]
        items.sort(key=lambda it: (order.get(it.device, 10 ** 6), rq.natural_name_key(it.name)))
        ax.set_facecolor(T.SURFACE)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
        for sp in ("left", "bottom"):
            ax.spines[sp].set_color(T.BORDER_STRONG)
        ax.tick_params(labelsize=7.5, colors=T.MUTED, length=2)
        ax.grid(True, axis="y", color="#e9edf5", lw=0.7)
        if not items:
            ax.set_xticks([])
            ax.set_yticks([])
            ax.text(0.5, 0.5, "Q factors of the scanned devices appear here", transform=ax.transAxes,
                    ha="center", va="center", color=T.FAINT, fontsize=9)
            self.canvas.draw_idle()
            self._points = []
            return
        self._points = []
        xs, labels, last_row = [], [], None
        bounds = []
        for k, it in enumerate(items):
            d = lay.by_name().get(it.device) if lay is not None else None
            row = lay.row_names[d.line] if d is not None else "?"
            if row != last_row:
                bounds.append((k, row))
                last_row = row
            col = PARITY_COLOR.get(d.parity if d is not None else "", "#7a8499")
            vals = [r[key] for r in it.res if math.isfinite(r.get(key, math.nan)) and r[key] > 0]
            ax.scatter([k] * len(vals), vals, s=14, color=col, alpha=0.35, linewidths=0, zorder=2)
            b = it.best()
            if b is not None and math.isfinite(b.get(key, math.nan)) and b[key] > 0:
                sus = bool(rq.suspect_reason(b))
                ax.scatter([k], [b[key]], s=58, facecolors="white" if sus else col, edgecolors=col, linewidths=1.6,
                           zorder=3, picker=6, gid=it.name)
            xs.append(k)
            labels.append(it.device or it.name)
        for k, (start, row) in enumerate(bounds):
            if start:
                ax.axvline(start - 0.5, color=T.BORDER, lw=0.8, zorder=1)
            end = bounds[k + 1][0] if k + 1 < len(bounds) else len(items)
            ax.text((start + end - 1) / 2, 1.02, row, transform=ax.get_xaxis_transform(), ha="center", va="bottom",
                    fontsize=8, color=T.MUTED, fontweight="bold")
        ax.set_yscale("log")
        ax.set_xticks(xs)
        ax.set_xticklabels(labels, rotation=90 if len(labels) > 14 else 0, fontsize=7 if len(labels) > 14 else 7.5)
        ax.set_xlim(-0.6, len(items) - 0.4)
        ax.set_ylabel(qname, fontsize=8, color=T.MUTED)
        self.canvas.draw_idle()

    def _chart_pick(self, ev) -> None:
        name = ev.artist.get_gid()
        if name and self.tree.exists(name):
            self.tree.selection_set(name)
            self.tree.see(name)

    def _row_pick(self, _ev=None) -> None:
        sel = self.tree.selection()
        if not sel:
            return
        it = self.fitter.items.get(sel[0].split("|")[0])
        if it is not None and it.device:
            self.app.pick_device(it.device)
        if self.details is not None and it is not None:
            self.details.show(it.name)

    def open_details(self) -> None:
        sel = self.tree.selection()
        name = sel[0].split("|")[0] if sel else next(iter(sorted(self.fitter.items, key=rq.natural_name_key)), None)
        if self.details is None or not self.details.alive():
            self.details = QDetails(self)
        if name:
            self.details.show(name)
        self.details.w.lift()


class QDetails:
    """A window with one device's resonances and fits (prev / next through the devices)."""
    MAX_PLOTS = 4

    def __init__(self, page: QPage):
        self.page = page
        self.name: Optional[str] = None
        w = self.w = tk.Toplevel(page.p)
        w.title("Q factor fits")
        w.geometry("980x620")
        w.configure(bg=T.BG)
        body = ttk.Frame(w, style="App.TFrame", padding=12)
        body.pack(fill="both", expand=True)
        body.columnconfigure(0, weight=1)
        body.rowconfigure(2, weight=1)
        top = ttk.Frame(body, style="Card.TFrame", padding=(12, 8))
        top.grid(row=0, column=0, sticky="ew")
        top.columnconfigure(2, weight=1)
        ttk.Button(top, text="◀", width=3, command=lambda: self.step(-1)).grid(row=0, column=0)
        ttk.Button(top, text="▶", width=3, command=lambda: self.step(1)).grid(row=0, column=1, padx=(4, 12))
        self.head = tk.StringVar()
        self.sub = tk.StringVar()
        ttk.Label(top, textvariable=self.head, style="CardTitle.TLabel").grid(row=0, column=2, sticky="w")
        ttk.Label(top, textvariable=self.sub, style="CardHint.TLabel", wraplength=900, justify="left").grid(
            row=1, column=0, columnspan=3, sticky="w", pady=(4, 0))
        tf = ttk.Frame(body, style="Card.TFrame", padding=8)
        tf.grid(row=1, column=0, sticky="ew", pady=(10, 0))
        tf.columnconfigure(0, weight=1)
        cols = (("k", "#", 30), ("lam", "λ0 (nm)", 90), ("ql", "Q loaded", 140), ("qi", "Q intrinsic", 140),
                ("qb", "Q bus", 140), ("fwhm", "FWHM (pm)", 80), ("er", "ER (dB)", 70), ("r2", "R²", 70),
                ("note", "Note", 160))
        self.tree = ttk.Treeview(tf, columns=[c[0] for c in cols], show="headings", height=4, selectmode="none")
        for key, text, wd in cols:
            self.tree.heading(key, text=text, anchor="w")
            self.tree.column(key, width=wd, minwidth=30, anchor="w", stretch=key == "note")
        self.tree.tag_configure("warn", foreground=T.AMBER)
        self.tree.grid(row=0, column=0, sticky="ew")
        pf = ttk.Frame(body, style="Card.TFrame", padding=6)
        pf.grid(row=2, column=0, sticky="nsew", pady=(10, 0))
        pf.columnconfigure(0, weight=1)
        pf.rowconfigure(0, weight=1)
        self.fig = self.canvas = None
        if HAVE_MPL:
            self.fig = Figure(figsize=(9, 3.4), dpi=96)
            self.fig.patch.set_facecolor(T.SURFACE)
            self.canvas = FigureCanvasTkAgg(self.fig, master=pf)
            self.canvas.get_tk_widget().configure(highlightthickness=0)
            self.canvas.get_tk_widget().grid(row=0, column=0, sticky="nsew")
        w.bind("<Left>", lambda e: self.step(-1))
        w.bind("<Right>", lambda e: self.step(1))
        w.protocol("WM_DELETE_WINDOW", self.close)

    def alive(self) -> bool:
        try:
            return bool(self.w.winfo_exists())
        except tk.TclError:
            return False

    def close(self) -> None:
        self.page.details = None
        self.w.destroy()

    def names(self) -> List[str]:
        return sorted(self.page.fitter.items, key=rq.natural_name_key)

    def step(self, k: int) -> None:
        names = self.names()
        if not names:
            return
        i = names.index(self.name) if self.name in names else -1
        self.show(names[(i + k) % len(names)])

    def changed(self, it: QItem) -> None:
        if it.name == self.name and self.alive():
            self.show(it.name)

    def show(self, name: str) -> None:
        it = self.page.fitter.items.get(name)
        if it is None:
            return
        self.name = name
        self.head.set(f"{it.device or it.name}    ({it.name})")
        rings = self.page._rings(it.device)
        e = it.entry or {}
        used = it.used or {}
        wl = used.get("wl") or [-math.inf, math.inf]
        how = "whole scan" if not math.isfinite(wl[0]) else f"{wl[0]:g}-{wl[1]:g} nm"
        state = {"waiting": "waiting for its scan", "queued": "waiting to be fitted", "fitting": "fitting...",
                 "note": it.note}.get(it.state, "")
        self.sub.set((f"Rings: {rings}.   " if rings else "") + (f"{it.path}" if it.path else "no file yet")
                     + (f"\nfitted {it.when} ({how}, detector {used.get('opts', {}).get('SignalCol', 2) - 1})"
                        if it.state == "done" else f"\n{state}")
                     + (f"\nERROR: {e['error']}" if e.get("error") else "")
                     + (f"\nno resonance found ({e.get('why', '')})" if it.state == "done" and not it.res
                        and not e.get("error") else ""))
        self.tree.delete(*self.tree.get_children())
        for k, r in enumerate(sorted(it.res, key=lambda r: r["lambda0_nm"]), 1):
            why = rq.suspect_reason(r)
            self.tree.insert("", "end", values=(k, f"{r['lambda0_nm']:.5f}", q5(r["Q_loaded"], r.get("Q_loaded_err")),
                                                q5(r["Q_intrinsic"], r.get("Q_intrinsic_err")),
                                                q5(r["Q_bus"], r.get("Q_bus_err")), num(r["FWHM_pm"], 3),
                                                num(r["ER_dB"], 2), num(r["R2"], 4), why),
                             tags=("warn",) if why else ())
        self.tree.configure(height=max(1, min(len(it.res), 6)))
        self._plot(it)

    def _plot(self, it: QItem) -> None:
        if self.fig is None:
            return
        fig = self.fig
        fig.clear()
        fits = (it.entry or {}).get("fits") or [] if it.state == "done" else []
        if not fits:
            fig.text(0.5, 0.5, "no fits to show", ha="center", va="center", color=T.FAINT)
        else:
            show = fits[:self.MAX_PLOTS]
            for c, f in enumerate(show):
                ax = fig.add_subplot(1, len(show), c + 1)
                x, yb, ff = f["x"], f["y"] / f["base"], f["yfit"] / f["base"]
                ax.plot(x, ff, "-", lw=1.4, color=T.RED, alpha=0.85, zorder=2, label="fit")
                ax.plot(x, yb, "o", ms=3.2, mfc=T.ACCENT, mec="white", mew=0.4, alpha=0.9, zorder=3, label="data")
                ax.set_title(f"{f['x0'][0]:.3f} nm   $Q_L$ " + ", ".join(q5(q) for q in f["Q"]), fontsize=8)
                ax.set_ylim(min(0.0, float(min(yb))), 1.1)
                ax.tick_params(labelsize=7, colors=T.MUTED)
                ax.grid(True, color="#e9edf5")
                for sp in ("top", "right"):
                    ax.spines[sp].set_visible(False)
                ax.xaxis.get_major_formatter().set_useOffset(False)
                for lab in ax.get_xticklabels():
                    lab.set_rotation(20)
            if len(fits) > self.MAX_PLOTS:
                fig.text(0.99, 0.01, f"+{len(fits) - self.MAX_PLOTS} more fit windows", ha="right", va="bottom",
                         fontsize=7, color=T.FAINT)
            try:
                fig.tight_layout(pad=0.6)
            except Exception:                                   # noqa: BLE001
                pass
        self.canvas.draw_idle()
