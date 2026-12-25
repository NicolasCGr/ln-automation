"""
Ring Q-factor analysis: a separate window for the scans the control panel saves.

    py -3.12 q_gui.py

Add the scan files (TOPAS "Export data" .csv: A0.csv, A1.csv, ...) by "Add scan files...",
"Add folder...", Ctrl+V (paths copied in Explorer with Ctrl+Shift+C / "Copy as path") or by
dragging them in (needs `py -3.12 -m pip install tkinterdnd2`). "Fit Q factors" runs your
fit_ring_Q / batch_fit_Q on every file and puts the Q-factors next to each scan.

Two ways to run the fit (choose under "Fitting"):
  * Built-in: ring_q.py, a line-by-line Python port of fit_ring_Q.m and batch_fit_Q.m (checked
    against the .m files in Octave). No MATLAB needed; gives the plots in this window.
  * MATLAB: runs YOUR fit_ring_Q.m and batch_fit_Q.m in MATLAB (matlab -batch, R2019a or newer).
    Put the two .m files in the folder chosen there. Slower to start (MATLAB launches each run).
Both write Q_results.csv and Q_summary.csv (batch_fit_Q's two tables) next to the scans.

Needs: numpy; matplotlib for the plots (py -3.12 -m pip install matplotlib).
"""
from __future__ import annotations

import json
import math
import queue
import re
import shutil
import subprocess
import tempfile
import threading
import time
import tkinter as tk
import traceback
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

import numpy as np

import ring_q as rq

HERE = Path(__file__).resolve().parent
SETTINGS_FILE = HERE / "q_gui_settings.json"
SKIP_FILES = re.compile(r"^(row_.*|Q_results|Q_summary)\.csv$", re.IGNORECASE)
GREY, RED, AMBER, BLUE = "#8a9097", "#c0392b", "#a86f00", "#1f6feb"

try:
    import matplotlib
    matplotlib.use("TkAgg")
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
    HAVE_MPL = True
except Exception:                                    # noqa: BLE001
    HAVE_MPL = False

try:
    from tkinterdnd2 import DND_FILES, TkinterDnD
    HAVE_DND = True
except Exception:                                    # noqa: BLE001
    HAVE_DND = False

# fit_ring_Q options shown in the window: (key, label, kind, unit)   kind: f float, i int, of optional float,
# oi optional int, b bool, c choice
OPTIONS = [
    ("MinDepth", "MinDepth", "f", ""), ("StepWindow", "StepWindow", "f", "nm"), ("NumModes", "NumModes", "oi", ""),
    ("MinDepthNarrow", "MinDepthNarrow", "of", ""), ("EnvWindow", "EnvWindow", "f", "nm"),
    ("SmoothNm", "SmoothNm", "f", "nm"), ("WinFactor", "WinFactor", "f", ""), ("MinWin", "MinWin", "f", "nm"),
    ("ClusterFactor", "ClusterFactor", "f", ""), ("MinSignalFrac", "MinSignalFrac", "f", ""),
]
MAIN_OPTIONS = ("MinDepth", "StepWindow", "NumModes")

DEFAULTS = dict(
    wl_lo="1529.4", wl_hi="1530.5", dark_lo="1600", dark_hi="1630", signal_col="Fine In 1 (column 2)",
    coupling="under", baseline="1", robust=True, linearize=True, engine="builtin", matlab_exe="",
    m_dir=str(HERE), autosave=True, last_dir=str(HERE / "scans"), show_more=False,
    **{k: ("" if rq.DEFAULTS[k] is None else repr(rq.DEFAULTS[k])) for k, *_ in OPTIONS})
SIGNAL_COLS = {"Fine In 1 (column 2)": 2, "Fine In 2 (column 3)": 3}


def natural_key(p: Path):
    return [int(t) if t.isdigit() else t.lower() for t in re.split(r"(\d+)", p.name)]


def q5(q: float, err: float | None = None) -> str:
    """Q and its error with one shared exponent: 2.996e5 ± 0.011e5 (garbage like 7.6e-2 stays visible)."""
    if q is None or not math.isfinite(q):
        return "inf" if q == math.inf else ""
    e = int(math.floor(math.log10(abs(q)))) if q != 0 else 0
    s = f"{q / 10 ** e:.3f}e{e}"
    if err is not None and math.isfinite(err):
        s += f" ± {err / 10 ** e:.3f}e{e}"
    return s


def find_matlab() -> str:
    exe = shutil.which("matlab")
    if exe:
        return exe
    import glob
    hits = sorted(glob.glob(r"C:\Program Files\MATLAB\R*\bin\matlab.exe"))
    return hits[-1] if hits else ""


def decimate_minmax(x: np.ndarray, y: np.ndarray, n_out: int = 20000):
    """Keep the min and max of each bin so narrow dips survive plotting 2 million points."""
    if x.size <= n_out:
        return x, y
    nb = n_out // 2
    edges = np.linspace(0, x.size, nb + 1).astype(int)
    xs, ys = [], []
    for a, b in zip(edges[:-1], edges[1:]):
        if b <= a:
            continue
        seg = y[a:b]
        i, j = a + int(np.nanargmin(seg)), a + int(np.nanargmax(seg))
        for k in sorted((i, j)):
            xs.append(x[k])
            ys.append(y[k])
    return np.array(xs), np.array(ys)


class QApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.files: list[Path] = []
        self.results: dict[str, dict] = {}          # scan name -> dict(res, fits, info, error, engine)
        self.q: queue.Queue = queue.Queue()
        self.stop = threading.Event()
        self.running = False
        self.proc: subprocess.Popen | None = None
        self.s = {**DEFAULTS, **self._load()}
        root.title("Ring Q factors (fit_ring_Q / batch_fit_Q)")
        root.geometry("1180x900")
        root.minsize(980, 700)
        self._build()
        self._update_engine()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.bind_all("<Control-v>", self.on_paste)
        root.bind_all("<Control-V>", self.on_paste)
        root.after(50, self._pump)
        self.status("Add the scan files (Add scan files..., Add folder..., Ctrl+V or drag them in), then Fit Q factors."
                    + ("" if HAVE_MPL else "   (Plots need matplotlib: py -3.12 -m pip install matplotlib)"))

    # ------------------------------------------------------------ settings --
    def _load(self) -> dict:
        try:
            return json.loads(SETTINGS_FILE.read_text())
        except Exception:
            return {}

    def _save(self) -> None:
        try:
            d = dict(wl_lo=self.wl_lo.get(), wl_hi=self.wl_hi.get(), dark_lo=self.dark_lo.get(), dark_hi=self.dark_hi.get(),
                     signal_col=self.signal.get(), coupling=self.coupling.get(), baseline=self.baseline.get(),
                     robust=self.robust.get(), linearize=self.linearize.get(), engine=self.engine.get(),
                     matlab_exe=self.matlab_exe.get(), m_dir=self.m_dir.get(), autosave=self.autosave.get(),
                     last_dir=self.s.get("last_dir", ""), show_more=self.show_more.get(),
                     **{k: v.get() for k, v in self.opt_vars.items()})
            SETTINGS_FILE.write_text(json.dumps(d, indent=2))
        except Exception:
            pass

    # ------------------------------------------------------------------ UI --
    def _build(self) -> None:
        s = self.s
        style = ttk.Style()
        style.configure("Run.TButton", font=("TkDefaultFont", 11, "bold"), padding=(14, 6))
        style.configure("Hint.TLabel", foreground=GREY)
        outer = ttk.Frame(self.root, padding=8)
        outer.pack(fill="both", expand=True)
        outer.columnconfigure(0, weight=1)
        outer.rowconfigure(3, weight=1)

        # files bar
        fb = ttk.Frame(outer)
        fb.grid(row=0, column=0, sticky="ew")
        for text, cmd in (("Add scan files...", self.on_add_files), ("Add folder...", self.on_add_folder),
                          ("Paste (Ctrl+V)", self.on_paste), ("Remove selected", self.on_remove),
                          ("Clear all", self.on_clear)):
            ttk.Button(fb, text=text, command=cmd).pack(side="left", padx=(0, 6))
        self.n_files = tk.StringVar(value="No scans yet")
        ttk.Label(fb, textvariable=self.n_files, style="Hint.TLabel").pack(side="left", padx=(10, 0))
        ttk.Label(fb, text=("drag & drop files onto the list" if HAVE_DND else
                            "drag & drop: py -3.12 -m pip install tkinterdnd2"), style="Hint.TLabel").pack(side="right")

        # settings
        st = ttk.LabelFrame(outer, text="Fit settings (fit_ring_Q options; defaults are the script's)", padding=(8, 4))
        st.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        E = lambda parent, var, w=7: ttk.Entry(parent, textvariable=var, width=w, justify="right")
        r0 = ttk.Frame(st)
        r0.grid(row=0, column=0, sticky="w")
        self.wl_lo, self.wl_hi = tk.StringVar(value=s["wl_lo"]), tk.StringVar(value=s["wl_hi"])
        self.dark_lo, self.dark_hi = tk.StringVar(value=s["dark_lo"]), tk.StringVar(value=s["dark_hi"])
        ttk.Label(r0, text="Wavelength window (WlRange)").pack(side="left")
        E(r0, self.wl_lo, 9).pack(side="left", padx=(6, 2))
        ttk.Label(r0, text="to").pack(side="left")
        E(r0, self.wl_hi, 9).pack(side="left", padx=2)
        ttk.Label(r0, text="nm (both empty = whole scan)", style="Hint.TLabel").pack(side="left", padx=(2, 16))
        ttk.Label(r0, text="DarkRange").pack(side="left")
        E(r0, self.dark_lo, 6).pack(side="left", padx=(6, 2))
        ttk.Label(r0, text="to").pack(side="left")
        E(r0, self.dark_hi, 6).pack(side="left", padx=2)
        ttk.Label(r0, text="nm", style="Hint.TLabel").pack(side="left", padx=(2, 16))
        self.signal = tk.StringVar(value=s["signal_col"] if s["signal_col"] in SIGNAL_COLS else "Fine In 1 (column 2)")
        ttk.Label(r0, text="Signal").pack(side="left")
        ttk.Combobox(r0, textvariable=self.signal, values=list(SIGNAL_COLS), width=19, state="readonly").pack(side="left", padx=6)

        r1 = ttk.Frame(st)
        r1.grid(row=1, column=0, sticky="w", pady=(6, 0))
        self.opt_vars = {k: tk.StringVar(value=s[k]) for k, *_ in OPTIONS}
        for k, label, kind, unit in OPTIONS:
            if k not in MAIN_OPTIONS:
                continue
            ttk.Label(r1, text=label).pack(side="left")
            E(r1, self.opt_vars[k], 7).pack(side="left", padx=(6, 2))
            ttk.Label(r1, text=unit or (" " if kind[0] != "o" else "(empty = off)"), style="Hint.TLabel").pack(side="left", padx=(0, 14))
        self.coupling = tk.StringVar(value=s["coupling"])
        self.baseline = tk.StringVar(value=str(s["baseline"]))
        ttk.Label(r1, text="Coupling").pack(side="left")
        ttk.Combobox(r1, textvariable=self.coupling, values=("under", "over"), width=6, state="readonly").pack(side="left", padx=(6, 14))
        ttk.Label(r1, text="BaselineOrder").pack(side="left")
        ttk.Combobox(r1, textvariable=self.baseline, values=("0", "1", "2"), width=3, state="readonly").pack(side="left", padx=(6, 14))
        self.robust, self.linearize = tk.BooleanVar(value=s["robust"]), tk.BooleanVar(value=s["linearize"])
        ttk.Checkbutton(r1, text="Robust", variable=self.robust).pack(side="left", padx=(0, 8))
        ttk.Checkbutton(r1, text="Linearize", variable=self.linearize).pack(side="left", padx=(0, 14))
        self.show_more = tk.BooleanVar(value=s["show_more"])
        ttk.Checkbutton(r1, text="More options", variable=self.show_more, command=self._toggle_more).pack(side="left")

        self.more = ttk.Frame(st)
        for k, label, kind, unit in OPTIONS:
            if k in MAIN_OPTIONS:
                continue
            ttk.Label(self.more, text=label).pack(side="left")
            E(self.more, self.opt_vars[k], 7).pack(side="left", padx=(6, 2))
            ttk.Label(self.more, text=unit or ("(empty = auto)" if kind[0] == "o" else " "), style="Hint.TLabel").pack(side="left", padx=(0, 12))
        ttk.Button(self.more, text="Script defaults", command=self._reset_defaults).pack(side="left", padx=(8, 0))
        self._toggle_more()
        ttk.Label(st, text="StepWindow must be more than about 2x the dip FWHM (script help). Broad dips (e.g. ~100 pm) need "
                           "a larger StepWindow such as 0.5 nm, or their fit windows only cover the bottom of the dip "
                           "(such fits are marked 'suspect').", style="Hint.TLabel", wraplength=1120, justify="left").grid(
            row=3, column=0, sticky="w", pady=(4, 0))

        r4 = ttk.Frame(st)
        r4.grid(row=4, column=0, sticky="w", pady=(6, 0))
        self.engine = tk.StringVar(value=s["engine"])
        ttk.Label(r4, text="Fitting:").pack(side="left")
        ttk.Radiobutton(r4, text="Built-in (Python port of the two scripts, with plots)", value="builtin",
                        variable=self.engine, command=self._update_engine).pack(side="left", padx=(6, 12))
        ttk.Radiobutton(r4, text="MATLAB (runs your .m files)", value="matlab", variable=self.engine,
                        command=self._update_engine).pack(side="left")
        self.matlab_exe = tk.StringVar(value=s["matlab_exe"] or find_matlab())
        self.m_dir = tk.StringVar(value=s["m_dir"])
        self.mrow = ttk.Frame(st)
        self.mrow.grid(row=5, column=0, sticky="w", pady=(4, 0))
        ttk.Label(self.mrow, text="matlab.exe").pack(side="left")
        ttk.Entry(self.mrow, textvariable=self.matlab_exe, width=48).pack(side="left", padx=4)
        ttk.Button(self.mrow, text="...", width=3, command=self._browse_matlab).pack(side="left", padx=(0, 12))
        ttk.Label(self.mrow, text="folder with fit_ring_Q.m + batch_fit_Q.m").pack(side="left")
        ttk.Entry(self.mrow, textvariable=self.m_dir, width=40).pack(side="left", padx=4)
        ttk.Button(self.mrow, text="...", width=3, command=self._browse_mdir).pack(side="left")

        # action bar
        ab = ttk.Frame(outer)
        ab.grid(row=2, column=0, sticky="ew", pady=(8, 0))
        ab.columnconfigure(3, weight=1)
        self.btn_fit = ttk.Button(ab, text="Fit Q factors", style="Run.TButton", command=self.on_fit)
        self.btn_fit.grid(row=0, column=0)
        self.btn_stop = ttk.Button(ab, text="Stop", command=self.on_stop, state="disabled")
        self.btn_stop.grid(row=0, column=1, padx=6)
        self.autosave = tk.BooleanVar(value=s["autosave"])
        ttk.Checkbutton(ab, text="Save Q_results.csv / Q_summary.csv next to the scans", variable=self.autosave).grid(row=0, column=2, padx=(6, 10))
        self.prog = ttk.Progressbar(ab, maximum=1.0)
        self.prog.grid(row=0, column=3, sticky="ew")
        ttk.Button(ab, text="Save tables as...", command=self.on_save_as).grid(row=0, column=4, padx=(10, 4))
        ttk.Button(ab, text="Copy table", command=self.on_copy).grid(row=0, column=5)

        # results + plots
        pw = ttk.PanedWindow(outer, orient="vertical")
        pw.grid(row=3, column=0, sticky="nsew", pady=(8, 0))
        tf = ttk.Frame(pw)
        tf.columnconfigure(0, weight=1)
        tf.rowconfigure(0, weight=1)
        cols = (("lam", "Lambda0 (nm)", 100), ("ql", "Q loaded", 140), ("qi", "Q intrinsic", 140),
                ("qb", "Q bus", 140), ("fwhm", "FWHM (pm)", 85), ("er", "ER (dB)", 62), ("r2", "R2", 62),
                ("note", "Note", 300))
        self.tree = ttk.Treeview(tf, columns=[c[0] for c in cols], height=9)
        self.tree.heading("#0", text="Scan", anchor="w")
        self.tree.column("#0", width=150, minwidth=90, stretch=False)
        for key, text, w in cols:
            self.tree.heading(key, text=text, anchor="w")
            self.tree.column(key, width=w, minwidth=40, anchor="w", stretch=key == "note")
        self.tree.tag_configure("err", foreground=RED)
        self.tree.tag_configure("warn", foreground=AMBER)
        self.tree.tag_configure("busy", foreground=BLUE)
        self.tree.tag_configure("dim", foreground=GREY)
        sb = ttk.Scrollbar(tf, command=self.tree.yview)
        self.tree.configure(yscrollcommand=sb.set)
        self.tree.grid(row=0, column=0, sticky="nsew")
        sb.grid(row=0, column=1, sticky="ns")
        self.tree.bind("<<TreeviewSelect>>", lambda e: self.show_plots())
        if HAVE_DND:
            try:
                self.tree.drop_target_register(DND_FILES)
                self.tree.dnd_bind("<<Drop>>", self.on_drop)
            except Exception:                                # noqa: BLE001
                pass
        pw.add(tf, weight=1)

        pf = ttk.Frame(pw)
        pf.columnconfigure(0, weight=1)
        pf.rowconfigure(0, weight=1)
        self.plot_tabs = ttk.Notebook(pf)
        self.plot_tabs.grid(row=0, column=0, sticky="nsew")
        self.figs: dict[str, tuple] = {}
        for key, title in (("fits", "Fits"), ("dips", "Detected dips"), ("qwl", "Q vs wavelength"), ("all", "All scans")):
            fr = ttk.Frame(self.plot_tabs)
            self.plot_tabs.add(fr, text=f"  {title}  ")
            if HAVE_MPL:
                fig = Figure(figsize=(9, 3.4), dpi=90)
                canvas = FigureCanvasTkAgg(fig, master=fr)
                tb = NavigationToolbar2Tk(canvas, fr, pack_toolbar=False)
                tb.update()
                tb.pack(side="bottom", fill="x")
                canvas.get_tk_widget().pack(side="top", fill="both", expand=True)
                self.figs[key] = (fig, canvas)
            else:
                ttk.Label(fr, text="Plots need matplotlib:   py -3.12 -m pip install matplotlib", style="Hint.TLabel").pack(pady=40)
        self.plot_tabs.bind("<<NotebookTabChanged>>", lambda e: self.show_plots())
        pw.add(pf, weight=2)

        self.status_var = tk.StringVar()
        ttk.Label(outer, textvariable=self.status_var, style="Hint.TLabel", wraplength=1140, justify="left").grid(
            row=4, column=0, sticky="w", pady=(6, 0))
        self.log_text = tk.Text(outer, height=4, wrap="word", font=("Consolas", 9), relief="flat", state="disabled")
        self.log_text.grid(row=5, column=0, sticky="ew")

    def _toggle_more(self) -> None:
        if self.show_more.get():
            self.more.grid(row=2, column=0, sticky="w", pady=(6, 0))
        else:
            self.more.grid_remove()

    def _reset_defaults(self) -> None:
        for k, *_ in OPTIONS:
            self.opt_vars[k].set("" if rq.DEFAULTS[k] is None else repr(rq.DEFAULTS[k]))
        self.wl_lo.set("1529.4"), self.wl_hi.set("1530.5"), self.dark_lo.set("1600"), self.dark_hi.set("1630")
        self.coupling.set("under"), self.baseline.set("1"), self.robust.set(True), self.linearize.set(True)
        self.signal.set("Fine In 1 (column 2)")

    def _update_engine(self) -> None:
        if self.engine.get() == "matlab":
            self.mrow.grid()
        else:
            self.mrow.grid_remove()

    def _browse_matlab(self) -> None:
        p = filedialog.askopenfilename(title="matlab.exe", filetypes=[("matlab", "matlab*"), ("all", "*")])
        if p:
            self.matlab_exe.set(p)

    def _browse_mdir(self) -> None:
        d = filedialog.askdirectory(title="Folder with fit_ring_Q.m and batch_fit_Q.m", initialdir=self.m_dir.get() or str(HERE))
        if d:
            self.m_dir.set(d)

    # ----------------------------------------------------------- plumbing --
    def status(self, msg: str) -> None:
        self.status_var.set(msg)

    def log(self, msg: str) -> None:
        """Safe from any thread."""
        def apply():
            self.log_text.configure(state="normal")
            self.log_text.insert("end", msg.rstrip() + "\n")
            self.log_text.see("end")
            self.log_text.configure(state="disabled")
        self.q.put(apply)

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
                except Exception:                            # noqa: BLE001
                    traceback.print_exc()
        finally:
            self.root.after(50, self._pump)

    # -------------------------------------------------------------- files --
    def add_paths(self, paths) -> int:
        added = 0
        for p in paths:
            p = Path(str(p).strip().strip('"'))
            if not str(p) or not p.exists():
                continue
            cands = sorted(p.glob("*.csv"), key=natural_key) if p.is_dir() else [p]
            for f in cands:
                if f.suffix.lower() != ".csv" or SKIP_FILES.match(f.name):
                    continue
                f = f.resolve()
                if f not in self.files:
                    self.files.append(f)
                    added += 1
                self.s["last_dir"] = str(f.parent)
        if added:
            self.files.sort(key=natural_key)
            self.refresh_tree()
        return added

    def on_add_files(self) -> None:
        ps = filedialog.askopenfilenames(title="Scan files (TOPAS Export data .csv)", initialdir=self.s.get("last_dir") or str(HERE),
                                         filetypes=[("Scan files", "*.csv"), ("All files", "*.*")])
        if ps:
            n = self.add_paths(ps)
            self.status(f"Added {n} scan(s).")

    def on_add_folder(self) -> None:
        d = filedialog.askdirectory(title="Folder with scan files", initialdir=self.s.get("last_dir") or str(HERE))
        if d:
            n = self.add_paths([d])
            self.status(f"Added {n} scan(s) from {d} (row_*.csv, Q_results.csv and Q_summary.csv are skipped).")

    def on_paste(self, _event=None):
        try:
            text = self.root.clipboard_get()
        except tk.TclError:
            text = ""
        cand = [t for t in re.split(r'[\r\n]+|"\s+"', text) if t.strip()]
        n = self.add_paths(cand)
        if n:
            self.status(f"Pasted {n} scan(s).")
        elif isinstance(_event, tk.Event) and isinstance(_event.widget, (tk.Entry, ttk.Entry)):
            return None                                       # normal paste into a text box
        else:
            self.status("The clipboard has no scan file paths. In Explorer select the files, press Ctrl+Shift+C "
                        "(or Shift+right-click > Copy as path), then Ctrl+V here.")
        return "break"

    def on_drop(self, event) -> None:
        n = self.add_paths(self.root.tk.splitlist(event.data))
        self.status(f"Added {n} scan(s).")

    def on_remove(self) -> None:
        names = set()
        for iid in self.tree.selection():
            names.add(iid.split("|")[0])
        self.files = [f for f in self.files if rq.scan_name(f) not in names]
        for n in names:
            self.results.pop(n, None)
        self.refresh_tree()

    def on_clear(self) -> None:
        if self.running:
            return
        self.files, self.results = [], {}
        self.refresh_tree()
        self.show_plots()

    # -------------------------------------------------------------- table --
    def refresh_tree(self) -> None:
        sel = self.tree.selection()
        self.tree.delete(*self.tree.get_children())
        for f in self.files:
            self._fill_row(rq.scan_name(f))
        self.n_files.set(f"{len(self.files)} scan(s)" if self.files else "No scans yet")
        for iid in sel:
            if self.tree.exists(iid):
                self.tree.selection_add(iid)

    def _fill_row(self, name: str) -> None:
        iid = name
        if self.tree.exists(iid):
            self.tree.delete(iid)
        idx = next((i for i, f in enumerate(self.files) if rq.scan_name(f) == name), "end")
        r = self.results.get(name)
        if r is None:
            self.tree.insert("", idx, iid=iid, text=name, values=("", "", "", "", "", "", "", "not fitted yet"), tags=("dim",))
            return
        if r.get("running"):
            self.tree.insert("", idx, iid=iid, text=name, values=("", "", "", "", "", "", "", r.get("note", "fitting...")), tags=("busy",))
            return
        if r.get("error"):
            self.tree.insert("", idx, iid=iid, text=name, values=("", "", "", "", "", "", "", "ERROR: " + r["error"]), tags=("err",))
            return
        res = r.get("res") or []
        if not res:
            self.tree.insert("", idx, iid=iid, text=name, values=("", "—", "", "", "", "", "", "no resonance found (" +
                             r.get("why", "none passed MinDepth / clean-up") + ")"), tags=("warn",))
            return
        notes = [rq.suspect_reason(e) for e in res]
        if len(res) == 1:
            e = res[0]
            self.tree.insert("", idx, iid=iid, text=name, values=self._vals(e, notes[0]), tags=("warn",) if notes[0] else ())
            return
        n_bad = sum(1 for nt in notes if nt)
        summary = f"{len(res)} resonances" + (f", {n_bad} suspect" if n_bad else "")
        self.tree.insert("", idx, iid=iid, text=name, open=True,
                         values=("", ", ".join(q5(e["Q_loaded"]) for e in res), "", "", "", "", "", summary),
                         tags=("warn",) if n_bad else ())
        for k, (e, nt) in enumerate(zip(res, notes), 1):
            self.tree.insert(iid, "end", iid=f"{iid}|{k}", text=f"   #{k}", values=self._vals(e, nt), tags=("warn",) if nt else ())

    @staticmethod
    def _vals(e: dict, note: str) -> tuple:
        return (f"{e['lambda0_nm']:.5f}", q5(e["Q_loaded"], e.get("Q_loaded_err")), q5(e["Q_intrinsic"], e.get("Q_intrinsic_err")),
                q5(e["Q_bus"], e.get("Q_bus_err")), f"{e['FWHM_pm']:.3f}" if math.isfinite(e["FWHM_pm"]) else "",
                f"{e['ER_dB']:.2f}" if math.isfinite(e["ER_dB"]) else "", f"{e['R2']:.4f}" if math.isfinite(e["R2"]) else "",
                ("suspect: " + note) if note else "")

    # ---------------------------------------------------------------- run --
    def _options(self) -> tuple[list, dict]:
        def num(var, what, allow_empty=False):
            t = var.get().strip().replace(",", ".")
            if t == "" and allow_empty:
                return None
            try:
                return float(t)
            except ValueError:
                raise ValueError(f"{what}: '{var.get()}' is not a number") from None
        lo, hi = num(self.wl_lo, "Wavelength window", True), num(self.wl_hi, "Wavelength window", True)
        if (lo is None) != (hi is None):
            raise ValueError("Wavelength window: fill in both ends, or leave both empty for the whole scan")
        wl = [lo, hi] if lo is not None else [-math.inf, math.inf]
        if lo is not None and hi <= lo:
            raise ValueError("Wavelength window: the second number must be larger")
        dlo, dhi = num(self.dark_lo, "DarkRange", True), num(self.dark_hi, "DarkRange", True)
        if (dlo is None) != (dhi is None):
            raise ValueError("DarkRange: fill in both ends, or leave both empty for no offset subtraction")
        opts = dict(DarkRange=None if dlo is None else (dlo, dhi), SignalCol=SIGNAL_COLS[self.signal.get()],
                    Coupling=self.coupling.get(), BaselineOrder=int(self.baseline.get()),
                    Robust=self.robust.get(), Linearize=self.linearize.get())
        for k, label, kind, unit in OPTIONS:
            v = num(self.opt_vars[k], label, allow_empty=kind.startswith("o"))
            if v is not None and kind.endswith("i"):
                if v < 1 or v != int(v):
                    raise ValueError(f"{label} must be a whole number of at least 1 (or empty)")
                v = int(v)
            if v is not None and v < 0:
                raise ValueError(f"{label} must not be negative")
            opts[k] = v
        return wl, opts

    def on_fit(self) -> None:
        if self.running:
            return
        if not self.files:
            messagebox.showinfo("No scans", "Add some scan files first.", parent=self.root)
            return
        try:
            wl, opts = self._options()
        except ValueError as e:
            self.status(str(e))
            self.root.bell()
            return
        missing = [f for f in self.files if not f.exists()]
        if missing:
            self.status("Missing file(s): " + ", ".join(f.name for f in missing))
            self.root.bell()
            return
        engine = self.engine.get()
        if engine == "matlab":
            exe, mdir = self.matlab_exe.get().strip(), Path(self.m_dir.get().strip() or HERE)
            if not exe or not (Path(exe).exists() or shutil.which(exe)):
                self.status("MATLAB not found: choose matlab.exe (e.g. C:\\Program Files\\MATLAB\\R2024a\\bin\\matlab.exe), "
                            "or use the built-in fitting.")
                self.root.bell()
                return
            lack = [m for m in ("fit_ring_Q.m", "batch_fit_Q.m") if not (mdir / m).exists()]
            if lack:
                self.status(f"{' and '.join(lack)} not found in {mdir}: put your scripts there (or choose their folder).")
                self.root.bell()
                return
        self._save()
        files = list(self.files)
        for f in files:
            self.results[rq.scan_name(f)] = dict(running=True, note="waiting")
        self.refresh_tree()
        self.running = True
        self.stop.clear()
        self.btn_fit.configure(state="disabled")
        self.btn_stop.configure(state="normal")
        self.prog["value"] = 0
        target = self._run_builtin if engine == "builtin" else self._run_matlab
        threading.Thread(target=target, args=(files, wl, opts), daemon=True).start()

    def on_stop(self) -> None:
        self.stop.set()
        p = self.proc
        if p is not None and p.poll() is None:
            try:
                p.terminate()
            except Exception:                                # noqa: BLE001
                pass
        self.status("Stopping...")

    def _finish(self, files, t0: float, stopped: bool, engine: str) -> None:
        def apply():
            self.running = False
            self.btn_fit.configure(state="normal")
            self.btn_stop.configure(state="disabled")
            names = [rq.scan_name(f) for f in files]
            for n in names:
                r = self.results.get(n)
                if r and r.get("running"):
                    self.results[n] = dict(error="stopped before this scan was fitted") if stopped else dict(error="not fitted")
            self.refresh_tree()
            n_q = sum(len(self.results.get(n, {}).get("res") or []) for n in names)
            n_s = sum(1 for n in names for e in (self.results.get(n, {}).get("res") or []) if rq.suspect_reason(e))
            msg = (f"{'Stopped' if stopped else 'Done'} ({engine}, {time.monotonic() - t0:.0f} s): {n_q} resonance(s) in "
                   f"{len(names)} scan(s)" + (f", {n_s} marked suspect" if n_s else ""))
            if self.autosave.get() and not stopped:
                try:
                    a, _ = self._write_tables(files[0].parent, files)
                    msg += f". Saved {a.name} and Q_summary.csv in {a.parent}"
                except OSError as e:
                    msg += f". Could not save the tables ({e})"
            self.status(msg)
            self.log(msg)
            self.prog["value"] = 1.0 if not stopped else self.prog["value"]
            self.show_plots()
        self.post(apply)

    def _set_result(self, name: str, entry: dict) -> None:
        self.post(lambda: (self.results.__setitem__(name, entry), self._fill_row(name), self._maybe_plot(name)))

    def _maybe_plot(self, name: str) -> None:
        sel = self.tree.selection()
        if not sel or sel[0].split("|")[0] == name or self.plot_tabs.index("current") == 3:
            self.show_plots()

    def _run_builtin(self, files, wl, opts) -> None:
        t0 = time.monotonic()
        stopped = False
        for k, f in enumerate(files):
            if self.stop.is_set():
                stopped = True
                break
            name = rq.scan_name(f)
            self._set_result(name, dict(running=True, note="reading the file..."))

            def progress(msg, k=k, name=name):
                if self.stop.is_set():
                    raise rq.FitStopped()
                self.post(lambda: self.prog.configure(value=(k + 0.5) / len(files)))
                self.post(lambda: self.tree.exists(name) and self.tree.set(name, "note", msg))
            try:
                _, entry = rq.fit_one(f, wl, progress=progress, **opts)
            except rq.FitStopped:
                stopped = True
                break
            entry["engine"] = "built-in"
            if not entry["error"] and not entry["res"]:
                entry["why"] = "no dips deeper than MinDepth" if not len(entry["info"].get("pk", [])) else \
                    "dips found but no fit passed the clean-up"
            for m in entry["info"].get("messages", []):
                self.log(f"{name}: {m}")
            if entry["error"]:
                self.log(f"{name}: ERROR {entry['error']}")
            self._set_result(name, entry)
            self.post(lambda k=k: self.prog.configure(value=(k + 1) / len(files)))
        self._finish(files, t0, stopped, "built-in")

    # --------------------------------------------------------------- MATLAB --
    @staticmethod
    def _mstr(s: str) -> str:
        return "'" + str(s).replace("'", "''") + "'"

    def _mval(self, v) -> str:
        if v is None:
            return "[]"
        if isinstance(v, bool):
            return "true" if v else "false"
        if isinstance(v, str):
            return self._mstr(v)
        if isinstance(v, (tuple, list)):
            return "[" + " ".join(self._mval(x) for x in v) + "]"
        if isinstance(v, float) and math.isinf(v):
            return "Inf" if v > 0 else "-Inf"
        return repr(v)

    def matlab_driver(self, files, wl, opts, outdir: Path) -> str:
        args = ", ".join(f"{self._mstr(k)}, {self._mval(v)}" for k, v in opts.items())
        return "\n".join([
            "warning('off', 'MATLAB:table:ModifiedAndSavedVarnames');",
            f"addpath({self._mstr(self.m_dir.get().strip() or HERE)});",
            f"cd({self._mstr(outdir)});",
            "files = {" + ", ".join(self._mstr(f) for f in files) + "};",
            f"[T, Qmat] = batch_fit_Q(files, {self._mval(wl)}, {args});",
            "figs = findobj('Type', 'figure', 'Name', 'Resonance fits');",
            "if ~isempty(figs), set(figs(1), 'Position', [0 0 1400 900]); saveas(figs(1), 'all_fits.png'); end",
            "disp('QGUI_DONE');",
        ]) + "\n"

    def _run_matlab(self, files, wl, opts) -> None:
        t0 = time.monotonic()
        outdir = Path(tempfile.mkdtemp(prefix="qgui_"))
        stopped = False
        try:
            (outdir / "qgui_driver.m").write_text(self.matlab_driver(files, wl, opts, outdir), encoding="utf-8")
            cmd = [self.matlab_exe.get().strip(), "-batch", f"cd({self._mstr(outdir)}); qgui_driver"]
            self.log("MATLAB: starting (this takes a while the first time) ...")
            for f in files:
                self._set_result(rq.scan_name(f), dict(running=True, note="MATLAB running..."))
            kw = dict(creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
            self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                         errors="replace", cwd=str(outdir), **kw)
            done = False
            for line in self.proc.stdout:
                line = line.rstrip()
                if not line:
                    continue
                if "QGUI_DONE" in line:
                    done = True
                    continue
                self.log("MATLAB: " + line)
                m = re.match(r"^=+ (.+?) =+$", line.strip())
                if m:
                    nm = rq.scan_name(m.group(1))
                    self._set_result(nm, dict(running=True, note="MATLAB fitting..."))
                    idx = next((i for i, f in enumerate(files) if rq.scan_name(f) == nm), 0)
                    self.post(lambda i=idx: self.prog.configure(value=(i + 0.5) / len(files)))
            code = self.proc.wait()
            stopped = self.stop.is_set()
            if stopped:
                return
            table = outdir / "Q_results.csv"
            if code != 0 or not done or not table.exists():
                raise RuntimeError(f"MATLAB ended with code {code} and no results (see the log above)")
            rows = self._read_q_results(table)
            png = outdir / "all_fits.png"
            for f in files:
                name = rq.scan_name(f)
                res = [r for r in rows if r["file"] == name and math.isfinite(r["lambda0_nm"])]
                entry = dict(res=res, fits=[], info={}, error="", engine="MATLAB",
                             png=str(png) if png.exists() else "")
                if not res:
                    entry["why"] = "MATLAB found none; see the log"
                self._set_result(name, entry)
        except Exception as e:                                # noqa: BLE001
            self.log(f"MATLAB: ERROR {e}")
            for f in files:
                self._set_result(rq.scan_name(f), dict(error=f"MATLAB run failed: {e}"))
        finally:
            self.proc = None
            self._finish(files, t0, stopped, "MATLAB")

    @staticmethod
    def _read_q_results(path: Path) -> list[dict]:
        import csv
        out = []
        with open(path, newline="", encoding="utf-8-sig") as fh:
            for row in csv.DictReader(fh):
                def g(k):
                    try:
                        return float(row.get(k, "nan"))
                    except ValueError:
                        return math.nan
                out.append(dict(file=rq.scan_name(re.split(r"[\\/]", row.get("File", ""))[-1]), lambda0_nm=g("Lambda0_nm"),
                                Q_loaded=g("Q_loaded"), Q_loaded_err=g("Q_err"), Q_intrinsic=g("Q_intrinsic"),
                                Q_intrinsic_err=g("Qi_err"), Q_bus=g("Q_bus"), Q_bus_err=g("Qbus_err"),
                                FWHM_pm=g("FWHM_pm"), ER_dB=g("ER_dB"), R2=g("R2"), Tmin=10 ** (-g("ER_dB") / 10)))
        return out

    # ------------------------------------------------------------- tables --
    def _tables(self, files):
        names = [rq.scan_name(f) for f in files]
        return rq.build_tables(names, {n: (self.results.get(n) or {}).get("res") or [] for n in names})

    def _write_tables(self, folder: Path, files=None):
        T, Qmat = self._tables(files or self.files)
        return rq.save_tables(folder, T, Qmat)

    def on_save_as(self) -> None:
        if not self.results:
            return
        d = filedialog.askdirectory(title="Folder for Q_results.csv and Q_summary.csv",
                                    initialdir=str(self.files[0].parent) if self.files else str(HERE))
        if d:
            a, b = self._write_tables(Path(d))
            self.status(f"Saved {a} and {b.name}")

    def on_copy(self) -> None:
        T, _ = self._tables(self.files)
        lines = ["\t".join(rq.T_COLUMNS)] + ["\t".join(rq._fmt(r[c]) for c in rq.T_COLUMNS) for r in T]
        self.root.clipboard_clear()
        self.root.clipboard_append("\n".join(lines))
        self.status(f"Copied {len(T)} row(s) (one per resonance, batch_fit_Q's Q_results columns) - paste into Excel.")

    # -------------------------------------------------------------- plots --
    def _selected_name(self) -> str | None:
        sel = self.tree.selection()
        if sel:
            return sel[0].split("|")[0]
        for f in self.files:
            n = rq.scan_name(f)
            if (self.results.get(n) or {}).get("res"):
                return n
        return None

    def show_plots(self) -> None:
        if not HAVE_MPL:
            return
        tab = ("fits", "dips", "qwl", "all")[self.plot_tabs.index("current")]
        fig, canvas = self.figs[tab]
        fig.clear()
        try:
            getattr(self, f"_plot_{tab}")(fig)
        except Exception as e:                                # noqa: BLE001
            fig.clear()
            fig.text(0.5, 0.5, f"Could not draw this plot: {e}", ha="center", va="center", color=RED)
        canvas.draw_idle()

    def _empty(self, fig, text: str) -> None:
        fig.text(0.5, 0.5, text, ha="center", va="center", color=GREY)

    def _plot_fits(self, fig) -> None:
        name = self._selected_name()
        r = self.results.get(name or "") or {}
        if r.get("png") and not r.get("fits"):
            import matplotlib.image as mpimg
            ax = fig.add_subplot(111)
            ax.imshow(mpimg.imread(r["png"]))
            ax.set_axis_off()
            ax.set_title("MATLAB's 'Resonance fits' figure (all scans)", fontsize=9)
            return
        fits = r.get("fits") or []
        if not fits:
            self._empty(fig, "Select a fitted scan to see its fits" if not name else f"{name}: no fits to show")
            return
        n = len(fits)
        ncol = int(math.ceil(math.sqrt(n)))
        nrow = int(math.ceil(n / ncol))
        for c, f in enumerate(fits):
            ax = fig.add_subplot(nrow, ncol, c + 1)
            x, yb, ff = f["x"], f["y"] / f["base"], f["yfit"] / f["base"]
            step = max(1, x.size // 4000)
            ax.plot(x[::step], yb[::step], ".", ms=2, color="#0072bd")
            ax.plot(x, ff, "r-", lw=1.2)
            qs = ", ".join(f"{q / 1e5:.2f}" for q in f["Q"])
            ax.set_title(f"{name}:  {f['x0'][0]:.3f} nm\n$Q_L$ = {qs} ×10$^5$", fontsize=8)
            ax.set_ylim(min(0, float(np.min(yb))), 1.1)
            ax.tick_params(labelsize=7)
            ax.grid(True, alpha=0.3)
            ax.set_xlabel("Wavelength (nm)", fontsize=7)
            if c % ncol == 0:
                ax.set_ylabel("Norm. transmission", fontsize=7)
        fig.tight_layout()

    def _plot_dips(self, fig) -> None:
        name = self._selected_name()
        info = (self.results.get(name or "") or {}).get("info") or {}
        if "wl" not in info:
            self._empty(fig, "Select a scan fitted with the built-in fitting")
            return
        wl, tn, pk = info["wl"], info["tn"], info["pk"]
        ax = fig.add_subplot(111)
        xd, yd = decimate_minmax(wl, tn)
        ax.plot(xd, yd, color="#999999", lw=0.8)
        ax.plot(wl[pk], tn[pk], "rv", mfc="r")
        for k, p in enumerate(pk, 1):
            ax.text(wl[p], tn[p] - 0.05, str(k), ha="center", va="top", fontsize=8)
        ax.set_xlabel("Wavelength (nm)")
        ax.set_ylabel("Envelope-normalized transmission")
        ax.set_ylim(-0.1, 1.2)
        ax.grid(True, alpha=0.3)
        ax.set_title(f"{name}: {len(pk)} dip(s) detected (red), before fitting and clean-up", fontsize=9)
        fig.tight_layout()

    def _plot_qwl(self, fig) -> None:
        name = self._selected_name()
        r = self.results.get(name or "") or {}
        res = r.get("res") or []
        if not res:
            self._empty(fig, "Select a scan with fitted resonances")
            return
        ax = fig.add_subplot(111)
        lam = np.array([e["lambda0_nm"] for e in res])
        for key, err, mk, lab in (("Q_loaded", "Q_loaded_err", "o", "$Q_{loaded}$"), ("Q_intrinsic", "Q_intrinsic_err", "s", "$Q_{intrinsic}$"),
                                  ("Q_bus", "Q_bus_err", "^", "$Q_{bus}$")):
            q = np.array([e[key] for e in res], dtype=float)
            dq = np.array([e[err] for e in res], dtype=float)
            lo = np.minimum(dq, 0.9 * q)
            ax.errorbar(lam, q, yerr=[lo, dq], fmt=mk, label=lab, capsize=3)
        ax.set_yscale("log")
        ax.set_xlabel("Wavelength (nm)")
        ax.set_ylabel("Q")
        ax.legend(fontsize=8)
        ax.grid(True, which="both", alpha=0.3)
        if lam.size == 1:
            ax.set_xlim(lam[0] - 0.5, lam[0] + 0.5)
        ax.set_title(f"{name}  ({self.coupling.get()}-coupled assumed)", fontsize=9)
        fig.tight_layout()

    def _plot_all(self, fig) -> None:
        names = [rq.scan_name(f) for f in self.files]
        pts = [(i, e) for i, n in enumerate(names) for e in ((self.results.get(n) or {}).get("res") or [])]
        if not pts:
            self._empty(fig, "Fit some scans to compare them here")
            return
        ax = fig.add_subplot(111)
        hidden = sum(1 for _, e in pts if not e["Q_loaded"] >= 1e3)
        pts = [(i, e) for i, e in pts if e["Q_loaded"] >= 1e3]
        good = [(i, e) for i, e in pts if not rq.suspect_reason(e)]
        bad = [(i, e) for i, e in pts if rq.suspect_reason(e)]
        for group, color, lab in ((good, "#0072bd", "$Q_{loaded}$"), (bad, AMBER, "suspect fit")):
            if group:
                x = [i for i, _ in group]
                y = [e["Q_loaded"] for _, e in group]
                dy = [min(e["Q_loaded_err"], 0.9 * e["Q_loaded"]) if math.isfinite(e["Q_loaded_err"]) else 0 for _, e in group]
                ax.errorbar(x, y, yerr=dy, fmt="o", color=color, label=lab, capsize=3)
        ax.set_xticks(range(len(names)))
        ax.set_xticklabels(names, rotation=0 if len(names) < 15 else 90, fontsize=8)
        ax.set_xlim(-0.5, len(names) - 0.5)
        ax.set_ylabel("Q loaded")
        ax.set_yscale("log")
        ax.grid(True, which="both", alpha=0.3)
        if pts:
            ax.legend(fontsize=8)
        ax.set_title("Loaded Q of every resonance, per scan" +
                     (f"   ({hidden} fit(s) with Q < 1000 not shown)" if hidden else ""), fontsize=9)
        fig.tight_layout()

    # -------------------------------------------------------------- close --
    def on_close(self) -> None:
        self.on_stop()
        self._save()
        self.root.destroy()


def main() -> None:
    global HAVE_DND
    root = None
    if HAVE_DND:
        try:
            root = TkinterDnD.Tk()
        except Exception:                                    # noqa: BLE001 - package without its tkdnd library
            HAVE_DND = False
    if root is None:
        root = tk.Tk()
    QApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
