"""
Q factor tab of the control panel (ln_gui.py).

Every scan the panel saves (Laser scan tab or Row) is fitted right after it is saved, with
fit_ring_Q / batch_fit_Q as ported in ring_q.py (checked against the .m files). The fit runs in a
separate worker process, so the motors, the power meter and the window are never held up while
the next sample is being optimized. There is one side tab per scan (A0, A1, ...) with its
resonances, Q factors and fits, and an "All scans" side tab with the whole row. The results also
go into Q_results.csv / Q_summary.csv in the scan folder (batch_fit_Q's two tables; rows of other
scans already in them are kept, the scan's own rows are replaced).

The main fit_ring_Q options are on the tab. The others (EnvWindow, SmoothNm, BaselineOrder, ...)
are taken from the Q-factor window's settings (q_gui_settings.json) if it has been used, otherwise
they are fit_ring_Q's defaults.
"""
from __future__ import annotations

import json
import math
import multiprocessing
import queue
import threading
import time
import tkinter as tk
import traceback
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime
from pathlib import Path
from tkinter import filedialog, ttk
from typing import Callable, Dict, List, Optional

import ring_q as rq

HERE = Path(__file__).resolve().parent
Q_GUI_SETTINGS = HERE / "q_gui_settings.json"
GREY, RED, AMBER, BLUE = "#8a9097", "#c0392b", "#a86f00", "#1f6feb"
SIGNAL_COLS = {"Fine In 1 (column 2)": 2, "Fine In 2 (column 3)": 3}
# options not on the tab: (q_gui settings key, fit_ring_Q option, kind)  kind f float / of optional float
HIDDEN_OPTIONS = (("EnvWindow", "EnvWindow", "f"), ("SmoothNm", "SmoothNm", "f"), ("WinFactor", "WinFactor", "f"),
                  ("MinWin", "MinWin", "f"), ("ClusterFactor", "ClusterFactor", "f"),
                  ("MinSignalFrac", "MinSignalFrac", "f"), ("MinDepthNarrow", "MinDepthNarrow", "of"))
MAX_PLOTS = 4

# defaults of the tab's own fields (the Q-factor window's defaults = batch_fit_Q / fit_ring_Q)
DEFAULTS = dict(q_wl_lo="1529.4", q_wl_hi="1530.5", q_dark_lo="1600", q_dark_hi="1630",
                q_signal="Fine In 1 (column 2)", q_mindepth="0.2", q_stepwindow="0.012", q_nummodes="",
                q_coupling="under", q_auto=True, q_tables=True)
_FROM_Q_GUI = dict(q_wl_lo="wl_lo", q_wl_hi="wl_hi", q_dark_lo="dark_lo", q_dark_hi="dark_hi", q_signal="signal_col",
                   q_mindepth="MinDepth", q_stepwindow="StepWindow", q_nummodes="NumModes", q_coupling="coupling")

try:
    import matplotlib
    matplotlib.use("TkAgg")
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    HAVE_MPL = True
except Exception:                                     # noqa: BLE001
    HAVE_MPL = False


def q5(q: Optional[float], err: Optional[float] = None) -> str:
    """Q and its error with one shared exponent: 2.996e5 ± 0.011e5 (as in the Q-factor window)."""
    if q is None or not isinstance(q, (int, float)) or not math.isfinite(q):
        return "inf" if q == math.inf else ""
    e = int(math.floor(math.log10(abs(q)))) if q != 0 else 0
    s = f"{q / 10 ** e:.3f}e{e}"
    if err is not None and math.isfinite(err):
        s += f" ± {err / 10 ** e:.3f}e{e}"
    return s


def _q_gui_settings() -> dict:
    try:
        return json.loads(Q_GUI_SETTINGS.read_text())
    except Exception:                                 # noqa: BLE001
        return {}


def initial_settings(saved: dict) -> dict:
    """The tab's settings: saved ones (ln_gui_settings.json), else the Q-factor window's, else defaults."""
    out = dict(DEFAULTS)
    if not any(k in saved for k in DEFAULTS):
        qg = _q_gui_settings()
        for k, qk in _FROM_Q_GUI.items():
            if qk in qg and isinstance(qg[qk], str):
                out[k] = qg[qk]
    out.update({k: saved[k] for k in DEFAULTS if k in saved})
    return out


class _Page:
    """One scan's side tab."""

    def __init__(self, name: str):
        self.name = name
        self.path: Optional[Path] = None
        self.entry: Optional[dict] = None             # the fit result (res, fits, info, error, why)
        self.state = "waiting"                        # waiting | queued | fitting | done | note
        self.note = ""                                # e.g. "damaged: not scanned"
        self.gen = 0                                  # bumped on every new fit request
        self.when = ""
        self.frame: Optional[ttk.Frame] = None
        self.widgets: dict = {}
        self.drawn = -1                               # gen whose plot is drawn


class QTab:
    def __init__(self, notebook: ttk.Notebook, settings: dict, post: Callable[[Callable[[], None]], None],
                 log: Callable[..., None]):
        self.nb, self.post, self.log = notebook, post, log
        self.s = initial_settings(settings)
        self.pages: Dict[str, _Page] = {}
        self.jobs: queue.Queue = queue.Queue()
        self.pending = 0
        self.busy_name = ""
        self._pool: Optional[ProcessPoolExecutor] = None
        self._pool_failed = False
        self._tables_warned: set = set()
        self._closing = False
        self._build()
        self._thread = threading.Thread(target=self._dispatch, daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------ UI --
    def _build(self) -> None:
        s = self.s
        style = ttk.Style()
        style.configure("Side.TNotebook", tabposition="wn")
        style.configure("Side.TNotebook.Tab", padding=(8, 4), font=("TkDefaultFont", 9), width=15, anchor="w")
        tab = self.tab = ttk.Frame(self.nb, padding=10)
        self.nb.add(tab, text="  Q factor  ")
        tab.columnconfigure(0, weight=1)
        ttk.Label(tab, text="Each scan is fitted with fit_ring_Q (the Python port of your script) as soon as it is "
                            "saved, on the Laser scan tab or in a Row, while the setup carries on. One side tab per "
                            "scan; the results also go into Q_results.csv / Q_summary.csv next to the scans.",
                  style="Hint.TLabel", wraplength=730, justify="left").grid(row=0, column=0, sticky="w")

        g = ttk.Frame(tab)
        g.grid(row=1, column=0, sticky="w", pady=(6, 0))
        E = lambda var, w=6: ttk.Entry(g, textvariable=var, width=w, justify="right")
        L = lambda text, **kw: ttk.Label(g, text=text, **kw)
        self.v = {k: tk.StringVar(value=s[k]) for k in ("q_wl_lo", "q_wl_hi", "q_dark_lo", "q_dark_hi", "q_signal",
                                                           "q_mindepth", "q_stepwindow", "q_nummodes", "q_coupling")}
        self.auto = tk.BooleanVar(value=bool(s["q_auto"]))
        self.tables = tk.BooleanVar(value=bool(s["q_tables"]))
        L("Fit window").grid(row=0, column=0, sticky="w")
        E(self.v["q_wl_lo"], 8).grid(row=0, column=1, padx=(6, 2))
        L("to").grid(row=0, column=2)
        E(self.v["q_wl_hi"], 8).grid(row=0, column=3, padx=2)
        L("nm (both empty: the whole scan)", style="Hint.TLabel").grid(row=0, column=4, columnspan=3, sticky="w")
        L("DarkRange").grid(row=0, column=7, sticky="e", padx=(12, 0))
        E(self.v["q_dark_lo"]).grid(row=0, column=8, padx=(6, 2))
        L("to").grid(row=0, column=9)
        E(self.v["q_dark_hi"]).grid(row=0, column=10, padx=2)
        L("nm").grid(row=0, column=11, sticky="w")
        L("MinDepth").grid(row=1, column=0, sticky="w", pady=(4, 0))
        E(self.v["q_mindepth"]).grid(row=1, column=1, padx=(6, 2), pady=(4, 0), sticky="w")
        L("StepWindow").grid(row=1, column=2, columnspan=2, sticky="e", pady=(4, 0))
        E(self.v["q_stepwindow"]).grid(row=1, column=4, padx=(6, 2), pady=(4, 0), sticky="w")
        L("nm   NumModes").grid(row=1, column=5, sticky="w", pady=(4, 0))
        E(self.v["q_nummodes"], 4).grid(row=1, column=6, padx=(4, 2), pady=(4, 0), sticky="w")
        L("Coupling").grid(row=1, column=7, sticky="e", padx=(12, 0), pady=(4, 0))
        ttk.Combobox(g, textvariable=self.v["q_coupling"], values=("under", "over"), width=6, state="readonly").grid(
            row=1, column=8, columnspan=2, sticky="w", padx=(6, 0), pady=(4, 0))
        ttk.Combobox(g, textvariable=self.v["q_signal"], values=list(SIGNAL_COLS), width=19, state="readonly").grid(
            row=1, column=10, columnspan=2, sticky="w", padx=(6, 0), pady=(4, 0))
        ck = ttk.Frame(tab)
        ck.grid(row=2, column=0, sticky="w", pady=(4, 0))
        ttk.Checkbutton(ck, text="Fit every scan as soon as it is saved", variable=self.auto).pack(side="left")
        ttk.Checkbutton(ck, text="Write Q_results.csv / Q_summary.csv next to the scans",
                        variable=self.tables).pack(side="left", padx=(16, 0))

        bar = ttk.Frame(tab)
        bar.grid(row=3, column=0, sticky="ew", pady=(6, 0))
        bar.columnconfigure(3, weight=1)
        ttk.Button(bar, text="Add scan files...", command=self.on_add).grid(row=0, column=0)
        ttk.Button(bar, text="Refit all", command=self.on_refit_all).grid(row=0, column=1, padx=6)
        ttk.Button(bar, text="Clear", command=self.on_clear).grid(row=0, column=2)
        self.status = tk.StringVar(value="No scans yet" + ("" if HAVE_MPL else
                                   "   (plots need matplotlib: py -3.12 -m pip install matplotlib)"))
        ttk.Label(bar, textvariable=self.status, style="Hint.TLabel").grid(row=0, column=3, sticky="w", padx=(10, 0))

        self.side = ttk.Notebook(tab, style="Side.TNotebook")
        self.side.grid(row=4, column=0, sticky="nsew", pady=(8, 0))
        self.side.bind("<<NotebookTabChanged>>", lambda e: self._on_side_tab())
        allf = ttk.Frame(self.side, padding=6)
        allf.columnconfigure(0, weight=1)
        self.side.add(allf, text="All scans")
        cols = (("lam", "λ0 (nm)", 76), ("ql", "Q loaded", 108), ("qi", "Q intrinsic", 108), ("qb", "Q bus", 108),
                ("fwhm", "FWHM (pm)", 70), ("er", "ER (dB)", 56), ("note", "Note", 50))
        self.all = ttk.Treeview(allf, columns=[c[0] for c in cols], height=12, selectmode="browse")
        self.all.heading("#0", text="Scan", anchor="w")
        self.all.column("#0", width=52, minwidth=40, stretch=False)
        for key, text, w in cols:
            self.all.heading(key, text=text, anchor="w")
            self.all.column(key, width=w, minwidth=40, anchor="w", stretch=key in ("ql", "qi", "qb", "note"))
        for tag, color in (("warn", AMBER), ("err", RED), ("dim", GREY), ("busy", BLUE)):
            self.all.tag_configure(tag, foreground=color)
        sb = ttk.Scrollbar(allf, command=self.all.yview)
        self.all.configure(yscrollcommand=sb.set)
        self.all.grid(row=0, column=0, sticky="nsew")
        sb.grid(row=0, column=1, sticky="ns")
        self.all.bind("<Double-1>", self._on_all_double)
        ttk.Label(allf, text="Double-click a scan to open its side tab. Q values are fit ± 1σ; amber = suspect fit "
                             "(see its tab).", style="Hint.TLabel").grid(row=1, column=0, columnspan=2, sticky="w",
                                                                         pady=(4, 0))

    def _make_page_frame(self, p: _Page) -> None:
        f = ttk.Frame(self.side, padding=6)
        f.columnconfigure(0, weight=1)
        w = p.widgets
        w["head"] = tk.StringVar(value=p.name)
        w["sub"] = tk.StringVar(value="")
        ttk.Label(f, textvariable=w["head"], font=("TkDefaultFont", 10, "bold")).grid(row=0, column=0, sticky="w")
        ttk.Label(f, textvariable=w["sub"], style="Hint.TLabel", wraplength=600, justify="left").grid(
            row=1, column=0, sticky="w")
        cols = (("k", "#", 22), ("lam", "λ0 (nm)", 76), ("ql", "Q loaded", 108), ("qi", "Q intrinsic", 108),
                ("qb", "Q bus", 108), ("fwhm", "FWHM (pm)", 70), ("er", "ER (dB)", 56), ("r2", "R²", 56))
        t = ttk.Treeview(f, columns=[c[0] for c in cols], show="headings", height=3, selectmode="none")
        for key, text, wd in cols:
            t.heading(key, text=text, anchor="w")
            t.column(key, width=wd, minwidth=24, anchor="w", stretch=key in ("ql", "qi", "qb", "r2"))
        t.tag_configure("warn", foreground=AMBER)
        t.grid(row=2, column=0, sticky="ew", pady=(4, 0))
        w["tree"] = t
        w["warn"] = tk.StringVar(value="")
        ttk.Label(f, textvariable=w["warn"], foreground=AMBER, wraplength=600, justify="left").grid(
            row=3, column=0, sticky="w")
        if HAVE_MPL:
            fig = Figure(figsize=(6.3, 2.05), dpi=96)
            canvas = FigureCanvasTkAgg(fig, master=f)
            canvas.get_tk_widget().grid(row=4, column=0, sticky="ew", pady=(2, 0))
            w["fig"], w["canvas"] = fig, canvas
        else:
            ttk.Label(f, text="Install matplotlib to see the fits here: py -3.12 -m pip install matplotlib",
                      style="Hint.TLabel").grid(row=4, column=0, sticky="w", pady=(8, 0))
        p.frame = f

    # -------------------------------------------------------- page state --
    def _page(self, name: str) -> _Page:
        p = self.pages.get(name)
        if p is None:
            p = self.pages[name] = _Page(name)
            self._make_page_frame(p)
            names = sorted(self.pages, key=rq.natural_name_key)
            pos = names.index(name) + 1                       # after "All scans"
            if pos >= len(self.side.tabs()):
                self.side.add(p.frame, text=name)
            else:
                self.side.insert(pos, p.frame, text=name)
        return p

    @staticmethod
    def _short(p: _Page) -> str:
        if p.state == "queued":
            return "queued"
        if p.state == "fitting":
            return "fitting..."
        if p.state == "note":
            return p.note.split(":")[0]
        if p.state == "waiting":
            return ""
        e = p.entry or {}
        if e.get("error"):
            return "error"
        res = e.get("res") or []
        if not res:
            return "no dip"
        good = [r for r in res if not rq.suspect_reason(r)]
        pick = (good or res)[0]
        more = f" +{len(res) - 1}" if len(res) > 1 else ""
        return q5(pick["Q_loaded"]) + more + ("" if good else " ?")

    def _refresh(self, p: _Page) -> None:
        """Redraw one page and its rows in 'All scans' (Tk thread)."""
        short = self._short(p)
        self.side.tab(p.frame, text=f"{p.name}   {short}" if short else p.name)
        w, e = p.widgets, p.entry or {}
        res = e.get("res") or []
        where = f"{p.path}" if p.path else "not saved yet"
        t = w["tree"]
        t.delete(*t.get_children())
        w["warn"].set("")
        if p.state == "waiting":
            w["head"].set(f"{p.name}: waiting for its scan")
            w["sub"].set("")
        elif p.state == "queued":
            w["head"].set(f"{p.name}: waiting to be fitted")
            w["sub"].set(where)
        elif p.state == "fitting":
            w["head"].set(f"{p.name}: fitting...")
            w["sub"].set(where)
        elif p.state == "note":
            w["head"].set(f"{p.name}: {p.note}")
            w["sub"].set(where if p.path else "")
        elif e.get("error"):
            w["head"].set(f"{p.name}: the fit failed")
            w["sub"].set(f"{where}\n{e['error']}")
        else:
            info = e.get("info") or {}
            head = (f"{p.name}: {len(res)} resonance{'s' if len(res) != 1 else ''}" if res else
                    f"{p.name}: no resonance found ({e.get('why', 'none passed MinDepth / the clean-up')})")
            w["head"].set(head)
            extra = []
            if info.get("dark_points") == 0:
                extra.append("no data in DarkRange, so no detector offset was subtracted")
            used = e.get("used") or {}
            wl = used.get("wl") or [-math.inf, math.inf]
            o = used.get("opts") or {}
            how = ("whole scan" if not math.isfinite(wl[0]) else f"{wl[0]:g}-{wl[1]:g} nm") + \
                (f", StepWindow {o['StepWindow']:g} nm, MinDepth {o['MinDepth']:g}" if "StepWindow" in o else "")
            w["sub"].set(f"{where}\nfitted {p.when} ({how}); {info.get('n_dips', 0)} dip(s) detected"
                         + ("\n" + "; ".join(extra) if extra else ""))
            warns = []
            for k, r in enumerate(res, 1):
                why = rq.suspect_reason(r)
                if why:
                    warns.append(f"#{k}: {why}")
                t.insert("", "end", values=(k, f"{r['lambda0_nm']:.5f}", q5(r["Q_loaded"], r.get("Q_loaded_err")),
                                            q5(r["Q_intrinsic"], r.get("Q_intrinsic_err")),
                                            q5(r["Q_bus"], r.get("Q_bus_err")), _num(r["FWHM_pm"], 3),
                                            _num(r["ER_dB"], 2), _num(r["R2"], 4)), tags=("warn",) if why else ())
            if warns:
                w["warn"].set("Suspect: " + "; ".join(warns))
            t.configure(height=min(max(len(res), 1), 6) if len(res) <= 6 else 6)
        self._fill_all(p)
        if self.side.select() == str(p.frame):
            self._draw(p)
        self._update_status()

    def _fill_all(self, p: _Page) -> None:
        iid = p.name
        if self.all.exists(iid):
            self.all.delete(iid)
        names = sorted(self.pages, key=rq.natural_name_key)
        idx = names.index(p.name)
        e = p.entry or {}
        res = e.get("res") or []
        if p.state != "done":
            text = {"waiting": "waiting for its scan", "queued": "waiting to be fitted", "fitting": "fitting...",
                    "note": p.note}.get(p.state, "")
            self.all.insert("", idx, iid=iid, text=p.name, values=("", text, "", "", "", "", ""),
                            tags=("busy",) if p.state in ("queued", "fitting") else ("dim",))
            return
        if e.get("error"):
            self.all.insert("", idx, iid=iid, text=p.name, values=("", "ERROR: " + e["error"], "", "", "", "", ""),
                            tags=("err",))
            return
        if not res:
            self.all.insert("", idx, iid=iid, text=p.name, values=("", "no resonance found", "", "", "", "", ""),
                            tags=("warn",))
            return

        def vals(r, note):
            return (f"{r['lambda0_nm']:.5f}", q5(r["Q_loaded"], r.get("Q_loaded_err")),
                    q5(r["Q_intrinsic"], r.get("Q_intrinsic_err")), q5(r["Q_bus"], r.get("Q_bus_err")),
                    _num(r["FWHM_pm"], 3), _num(r["ER_dB"], 2), note)
        notes = [rq.suspect_reason(r) for r in res]
        if len(res) == 1:
            self.all.insert("", idx, iid=iid, text=p.name, values=vals(res[0], "suspect" if notes[0] else ""),
                            tags=("warn",) if notes[0] else ())
            return
        n_bad = sum(1 for n in notes if n)
        self.all.insert("", idx, iid=iid, text=p.name, open=True,
                        values=(f"{len(res)} resonances", ", ".join(q5(r["Q_loaded"]) for r in res[:3])
                                + (" ..." if len(res) > 3 else ""), "", "", "", "", f"{n_bad} suspect" if n_bad else ""),
                        tags=("warn",) if n_bad else ())
        for k, (r, n) in enumerate(zip(res, notes), 1):
            self.all.insert(iid, "end", iid=f"{iid}|{k}", text=f"  #{k}", values=vals(r, "suspect" if n else ""),
                            tags=("warn",) if n else ())

    def _draw(self, p: _Page) -> None:
        w = p.widgets
        if not HAVE_MPL or "fig" not in w or p.drawn == p.gen:
            return
        fig = w["fig"]
        fig.clear()
        fits = (p.entry or {}).get("fits") or [] if p.state == "done" else []
        if not fits:
            msg = {"waiting": "no scan yet", "queued": "waiting to be fitted", "fitting": "fitting...",
                   "note": p.note}.get(p.state, "no fits to show")
            fig.text(0.5, 0.5, msg, ha="center", va="center", color=GREY)
        else:
            show = fits[:MAX_PLOTS]
            for c, f in enumerate(show):
                ax = fig.add_subplot(1, len(show), c + 1)
                x, yb, ff = f["x"], f["y"] / f["base"], f["yfit"] / f["base"]
                ax.plot(x, yb, ".", ms=1.5, color="#0072bd")
                ax.plot(x, ff, "r-", lw=1.1)
                qs = ", ".join(q5(q) for q in f["Q"])
                ax.set_title(f"{f['x0'][0]:.3f} nm   $Q_L$ {qs}", fontsize=7.5)
                ax.set_ylim(min(0.0, float(min(yb))), 1.1)
                ax.tick_params(labelsize=6.5)
                ax.grid(True, alpha=0.3)
                ax.xaxis.get_major_formatter().set_useOffset(False)
                for lab in ax.get_xticklabels():
                    lab.set_rotation(20)
            if len(fits) > MAX_PLOTS:
                fig.text(0.99, 0.01, f"+{len(fits) - MAX_PLOTS} more fit windows (q_gui.py shows all)",
                         ha="right", va="bottom", fontsize=7, color=GREY)
            try:
                fig.tight_layout(pad=0.4)
            except Exception:                         # noqa: BLE001
                pass
        w["canvas"].draw_idle()
        p.drawn = p.gen

    def _on_side_tab(self) -> None:
        sel = self.side.select()
        for p in self.pages.values():
            if p.frame is not None and str(p.frame) == sel:
                self._draw(p)

    def _on_all_double(self, _event=None) -> None:
        sel = self.all.selection()
        if not sel:
            return
        p = self.pages.get(sel[0].split("|")[0])
        if p is not None:
            self.side.select(p.frame)

    def _update_status(self) -> None:
        n_done = sum(1 for p in self.pages.values() if p.state == "done")
        parts = [f"{len(self.pages)} scan(s), {n_done} fitted"]
        if self.busy_name:
            parts.append(f"fitting {self.busy_name}" + (f", {self.pending} waiting" if self.pending else ""))
        self.status.set("; ".join(parts) + ("" if HAVE_MPL else "   (plots need matplotlib)"))

    # ------------------------------------------------------------ public --
    def settings(self) -> dict:
        return {**{k: v.get() for k, v in self.v.items()}, "q_auto": self.auto.get(), "q_tables": self.tables.get()}

    def prepare_row(self, names: List[str]) -> None:
        """A row is starting: one side tab per sample, waiting for its scan (Tk thread)."""
        for n in names:
            p = self._page(n)
            p.gen += 1
            p.state, p.entry, p.path, p.note = "waiting", None, None, ""
            self._refresh(p)

    def mark(self, name: str, note: str) -> None:
        """A sample that will not be scanned (damaged, stopped, ...). Safe from any thread."""
        def apply():
            p = self._page(name)
            if p.state in ("queued", "fitting", "done") and p.path is not None:
                return                                      # its scan exists: keep the fit
            p.gen += 1
            p.state, p.note = "note", note
            self._refresh(p)
        self.post(apply)

    def scan_saved(self, name: str, path: Path) -> None:
        """A scan was saved: fit it (if 'Fit every scan' is on). Safe from any thread."""
        def apply():
            p = self._page(name)
            p.path = Path(path)
            if not self.auto.get():
                p.gen += 1
                p.state, p.note, p.entry = "note", "saved, not fitted (automatic fitting is off: Refit all)", None
                self._refresh(p)
                return
            self._request(p)
        self.post(apply)

    # ------------------------------------------------------------ actions --
    def _options(self):
        """(WlRange, fit_ring_Q options) from the tab (+ the Q-factor window's other settings)."""
        def num(key, what, allow_empty=False):
            t = self.v[key].get().strip().replace(",", ".")
            if t == "" and allow_empty:
                return None
            try:
                return float(t)
            except ValueError:
                raise ValueError(f"{what}: '{self.v[key].get()}' is not a number") from None
        lo, hi = num("q_wl_lo", "Fit window", True), num("q_wl_hi", "Fit window", True)
        if (lo is None) != (hi is None):
            raise ValueError("Fit window: fill in both ends, or leave both empty for the whole scan")
        if lo is not None and hi <= lo:
            raise ValueError("Fit window: the second number must be larger")
        wl = [lo, hi] if lo is not None else [-math.inf, math.inf]
        dlo, dhi = num("q_dark_lo", "DarkRange", True), num("q_dark_hi", "DarkRange", True)
        if (dlo is None) != (dhi is None):
            raise ValueError("DarkRange: fill in both ends, or leave both empty for no offset subtraction")
        nm = num("q_nummodes", "NumModes", True)
        if nm is not None and (nm < 1 or nm != int(nm)):
            raise ValueError("NumModes must be a whole number of at least 1 (or empty)")
        opts = dict(DarkRange=None if dlo is None else (dlo, dhi), SignalCol=SIGNAL_COLS.get(self.v["q_signal"].get(), 2),
                    MinDepth=num("q_mindepth", "MinDepth"), StepWindow=num("q_stepwindow", "StepWindow"),
                    NumModes=None if nm is None else int(nm), Coupling=self.v["q_coupling"].get())
        qg = _q_gui_settings()
        for key, opt, kind in HIDDEN_OPTIONS:
            txt = str(qg.get(key, "")).strip()
            if txt in ("", "None"):
                if kind == "of":
                    opts[opt] = None
                continue
            try:
                opts[opt] = float(txt)
            except ValueError:
                pass
        for key, opt, conv in (("baseline", "BaselineOrder", int), ("robust", "Robust", bool),
                               ("linearize", "Linearize", bool)):
            if key in qg:
                try:
                    opts[opt] = conv(qg[key])
                except (TypeError, ValueError):
                    pass
        return wl, opts

    @staticmethod
    def _signal_column(path: Path, col: int) -> int:
        """The column of the chosen detector in this file: a file saved with one detector has only that one
        (wavelength + Fine In 2, say), so the choice is found by header name. ValueError if it is not saved."""
        try:
            with open(path, "r", encoding="utf-8-sig", errors="replace") as f:
                heads = [h.strip().strip('"') for h in f.readline().strip().split(";") if h.strip()]
        except OSError:
            return col
        port = f"Fine In {col - 1}"
        if not any("fine in" in h.lower() for h in heads[1:]):
            return col                              # unknown headers: by position, as fit_ring_Q does
        for i, h in enumerate(heads[1:], start=2):
            if port.lower() in h.lower():
                return i
        saved = ", ".join(h for h in heads[1:]) or "no detector"
        raise ValueError(f"{port} was not saved in this file (it has {saved}); choose that signal on the "
                         f"Q factor tab to fit it")

    def _request(self, p: _Page) -> None:
        try:
            wl, opts = self._options()
            if p.path is not None:
                opts["SignalCol"] = self._signal_column(p.path, opts["SignalCol"])
        except ValueError as e:
            p.gen += 1
            p.state, p.note = "note", f"not fitted: {e}"
            self._refresh(p)
            self.log(f"Q fit: {p.name} not fitted ({e}); fix it on the Q factor tab and press Refit all", "err")
            return
        p.gen += 1
        p.state = "queued"
        self.pending += 1
        self._refresh(p)
        self.jobs.put((p.name, p.gen, str(p.path), wl, opts, self.tables.get()))

    def on_add(self) -> None:
        files = filedialog.askopenfilenames(title="Scan files to fit", filetypes=[("Scan files", "*.csv"), ("All", "*.*")])
        for f in files:
            name = rq.scan_name(f)
            if name.lower().startswith("row_") or name in ("Q_results", "Q_summary"):
                continue
            p = self._page(name)
            p.path = Path(f)
            self._request(p)

    def on_refit_all(self) -> None:
        for p in sorted(self.pages.values(), key=lambda q: rq.natural_name_key(q.name)):
            if p.path is not None and p.path.exists():
                self._request(p)

    def on_clear(self) -> None:
        for p in list(self.pages.values()):
            if p.state in ("queued", "fitting"):
                continue                                    # keep what is still being fitted
            self.side.forget(p.frame)
            p.frame.destroy()
            if self.all.exists(p.name):
                self.all.delete(p.name)
            del self.pages[p.name]
        self.side.select(0)
        self._update_status()

    # ------------------------------------------------------------ worker --
    def _fit(self, path: str, wl, opts: dict) -> dict:
        """Fit in the worker process (falls back to this thread if processes cannot be started)."""
        if not self._pool_failed:
            try:
                if self._pool is None:
                    self._pool = ProcessPoolExecutor(max_workers=1, mp_context=multiprocessing.get_context("spawn"))
                return self._pool.submit(rq.fit_job, path, wl, opts).result()
            except Exception as e:                          # noqa: BLE001 - BrokenProcessPool, OSError, ...
                if self._closing:
                    raise
                self._pool_failed = True
                self.log(f"Q fit: could not use a separate process ({e.__class__.__name__}: {e}); fitting in the "
                         "control panel instead (the window may pause for a second per scan)", "err")
                try:
                    if self._pool is not None:
                        self._pool.shutdown(wait=False, cancel_futures=True)
                except Exception:                           # noqa: BLE001
                    pass
                self._pool = None
        return rq.fit_job(path, wl, opts)

    def _dispatch(self) -> None:
        while not self._closing:
            try:
                job = self.jobs.get(timeout=0.5)
            except queue.Empty:
                continue
            if job is None:
                break
            name, gen, path, wl, opts, tables = job
            self.busy_name = name
            self.post(lambda n=name, g=gen: self._started(n, g))
            t0 = time.monotonic()
            try:
                entry = self._fit(path, wl, opts)
            except Exception as e:                          # noqa: BLE001
                if self._closing:
                    break
                entry = dict(res=[], fits=[], info={}, error=f"{e.__class__.__name__}: {e}")
                with open(HERE / "ln_gui.log", "a", encoding="utf-8") as f:
                    f.write(traceback.format_exc())
            dt = time.monotonic() - t0
            entry["used"] = dict(wl=wl, opts=opts, path=path)
            saved = ""
            if tables and not entry.get("error"):
                folder = Path(path).parent
                try:
                    a, _ = rq.upsert_tables(folder, name, entry.get("res") or [])
                    saved = f"; tables updated in {a.parent}"
                except (OSError, ValueError) as e:
                    if str(folder) not in self._tables_warned:
                        self._tables_warned.add(str(folder))
                        self.log(f"Q fit: could not update Q_results.csv / Q_summary.csv in {folder} ({e})", "err")
            res = entry.get("res") or []
            if entry.get("error"):
                self.log(f"Q fit: {name}: ERROR {entry['error']}", "err")
            elif res:
                bad = sum(1 for r in res if rq.suspect_reason(r))
                self.log(f"Q fit: {name}: " + ", ".join(f"{r['lambda0_nm']:.3f} nm Q_L {q5(r['Q_loaded'], r['Q_loaded_err'])}"
                                                        for r in res[:4]) + (" ..." if len(res) > 4 else "")
                         + (f" ({bad} suspect)" if bad else "") + f"  [{dt:.1f} s{saved}]")
            else:
                self.log(f"Q fit: {name}: no resonance found ({entry.get('why', '')}){saved}")
            self.post(lambda n=name, g=gen, e=entry: self._finished(n, g, e))
            self.busy_name = ""

    def _started(self, name: str, gen: int) -> None:
        p = self.pages.get(name)
        self.pending = max(0, self.pending - 1)
        if p is not None and p.gen == gen:
            p.state = "fitting"
            self._refresh(p)

    def _finished(self, name: str, gen: int, entry: dict) -> None:
        p = self.pages.get(name)
        if p is None or p.gen != gen:
            self._update_status()
            return                                          # superseded by a newer request
        p.entry, p.state, p.when = entry, "done", datetime.now().strftime("%H:%M:%S")
        p.gen += 1                                          # redraw the plot
        self._refresh(p)

    def close(self) -> None:
        self._closing = True
        self.jobs.put(None)
        if self._pool is not None:
            try:
                self._pool.shutdown(wait=False, cancel_futures=True)
            except Exception:                               # noqa: BLE001
                pass


def _num(v, nd: int) -> str:
    return f"{v:.{nd}f}" if isinstance(v, (int, float)) and math.isfinite(v) else ""