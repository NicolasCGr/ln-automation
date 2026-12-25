"""
Detectors tab of the control panel (ln_gui.py): both detectors of every scan, matched up.

Every scan the panel saves (Laser scan tab or Row) is checked right after it is saved, in a background
thread: the scan viewer's finder (ln_scanview.find_resonances) lists the dips on detector 1 (through)
and the peaks on detector 2 (drop) and pairs each dip with the drop peak at the same wavelength. One
side tab per scan (A0, A1, ...) shows both detectors on a shared wavelength axis with the matched pairs
marked, the list of pairs, and "Open in viewer" (the zoomable viewer window; double-clicking a pair
opens it zoomed to that pair). An "All scans" side tab has one line per scan: how many dips / peaks,
how many matched and the median drop-peak minus through-dip offset. Nothing here changes the scan
files; "Save list..." writes the pairs to a CSV of your choice (same format as the viewer's list).
"""
from __future__ import annotations

import math
import queue
import threading
import time
import tkinter as tk
import traceback
from collections import OrderedDict
from datetime import datetime
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from typing import Callable, Dict, List, Optional

import numpy as np

import ln_scanview as sv
import ring_q as rq

HERE = Path(__file__).resolve().parent
GREY, RED, AMBER, BLUE = "#8a9097", "#c0392b", "#a86f00", "#1f6feb"
COLORS = sv.COLORS
PLOT_BINS = 1500                     # min / max envelope per bin for the tab's plot (narrow dips stay visible)
CACHE_SCANS = 3                      # scans kept in memory for "Open in viewer" (others are read from the file)
FLAT_V = 0.002                       # a detector that changes less than this over the scan is dark / unplugged

DEFAULTS = dict(d_mindepth="5", d_wl_lo="", d_wl_hi="", d_auto=True)

HAVE_MPL = sv.HAVE_MPL
if HAVE_MPL:
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg


def _envelope(x: np.ndarray, y: Optional[np.ndarray], nb: int):
    """(x per bin, min per bin, max per bin) over the whole scan, or None."""
    if y is None or x.size < 2:
        return None
    nb = max(1, min(nb, x.size))
    edges = np.linspace(0, x.size, nb + 1).astype(np.int64)
    starts = edges[:-1]
    yb_min = np.minimum.reduceat(y, starts)
    yb_max = np.maximum.reduceat(y, starts)
    xb = 0.5 * (x[starts] + x[np.maximum(edges[1:] - 1, starts)])
    return xb, yb_min.astype(np.float64), yb_max.astype(np.float64)


def analyse(data: sv.ViewData, lo_nm: Optional[float], hi_nm: Optional[float], min_depth: float) -> dict:
    """Everything one scan's side tab shows. Runs in the worker thread."""
    x = data.x
    if data.n < 2:
        raise ValueError("the scan has fewer than 2 rows")
    a = float(x[0]) if lo_nm is None else max(float(x[0]), lo_nm)
    b = float(x[-1]) if hi_nm is None else min(float(x[-1]), hi_nm)
    if b <= a:
        raise ValueError(f"the window {lo_nm:g}-{hi_nm:g} nm is outside the scan ({x[0]:.3f}-{x[-1]:.3f} nm)")
    rows, summary = sv.find_resonances(data, a, b, min_depth)
    stats = {}
    for k in (1, 2):
        y = data.y.get(k)
        if y is None:
            stats[k] = None
            continue
        stats[k] = dict(min=float(np.min(y)), max=float(np.max(y)), mean=float(np.mean(y)))
    pairs = [r for r in rows if r["dlam_pm"] is not None]
    firm = [r["dlam_pm"] for r in pairs if not r["shallow"]]
    offs = firm or [r["dlam_pm"] for r in pairs]
    warns = []
    for k in (1, 2):
        st = stats[k]
        if st is None:
            warns.append(f"detector {k} not in the file")
        elif st["max"] - st["min"] < FLAT_V:
            warns.append(f"detector {k} almost flat ({1000 * (st['max'] - st['min']):.1f} mV change): dark or unplugged?")
    return dict(rows=rows, summary=summary, window=(a, b), whole=lo_nm is None and hi_nm is None,
                n_dips=sum(1 for r in rows if r["dip"]), n_peaks=sum(1 for r in rows if r["peak"]),
                n_pairs=len(pairs), median_pm=float(np.median(offs)) if offs else None,
                stats=stats, warns=warns, n=data.n, span=(float(x[0]), float(x[-1])),
                env={k: _envelope(x, data.y.get(k), PLOT_BINS) for k in (1, 2)})


class _Page:
    def __init__(self, name: str):
        self.name = name
        self.path: Optional[Path] = None
        self.entry: Optional[dict] = None
        self.state = "waiting"            # waiting | queued | working | done | note
        self.note = ""
        self.gen = 0
        self.when = ""
        self.frame: Optional[ttk.Frame] = None
        self.w: dict = {}
        self.drawn = -1


class DetTab:
    def __init__(self, notebook: ttk.Notebook, settings: dict, post: Callable[[Callable[[], None]], None],
                 log: Callable[..., None], root: tk.Misc, det_names: Callable[[], dict]):
        self.nb, self.post, self.log, self.root, self.det_names = notebook, post, log, root, det_names
        self.s = {**DEFAULTS, **{k: settings[k] for k in DEFAULTS if k in settings}}
        self.pages: Dict[str, _Page] = {}
        self.jobs: queue.Queue = queue.Queue()
        self.pending = 0
        self.busy_name = ""
        self._cache: "OrderedDict[str, sv.ViewData]" = OrderedDict()     # key: str(path)
        self._cache_lock = threading.Lock()
        self._closing = False
        self._build()
        self._thread = threading.Thread(target=self._dispatch, daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------ UI --
    def _build(self) -> None:
        style = ttk.Style()
        style.configure("Side.TNotebook", tabposition="wn")
        style.configure("Side.TNotebook.Tab", padding=(8, 4), font=("TkDefaultFont", 9), width=15, anchor="w")
        tab = self.tab = ttk.Frame(self.nb, padding=10)
        self.nb.add(tab, text="  Detectors  ")
        tab.columnconfigure(0, weight=1)
        tab.rowconfigure(4, weight=1)
        ttk.Label(tab, text="Each scan saved on the Laser scan tab or in a Row is checked here: dips on detector 1 "
                            "are matched to the drop peaks on detector 2 at the same wavelength. One side tab per "
                            "scan; \"Open in viewer\" (or double-click a pair) opens the zoomable viewer.",
                  style="Hint.TLabel", wraplength=730, justify="left").grid(row=0, column=0, sticky="w")
        g = ttk.Frame(tab)
        g.grid(row=1, column=0, sticky="w", pady=(6, 0))
        self.v = {k: tk.StringVar(value=str(self.s[k])) for k in ("d_mindepth", "d_wl_lo", "d_wl_hi")}
        self.auto = tk.BooleanVar(value=bool(self.s["d_auto"]))
        ttk.Label(g, text="Dips at least").grid(row=0, column=0, sticky="w")
        ttk.Entry(g, textvariable=self.v["d_mindepth"], width=4, justify="right").grid(row=0, column=1, padx=(6, 2))
        ttk.Label(g, text="% deep;  wavelengths").grid(row=0, column=2, sticky="w")
        ttk.Entry(g, textvariable=self.v["d_wl_lo"], width=8, justify="right").grid(row=0, column=3, padx=(6, 2))
        ttk.Label(g, text="to").grid(row=0, column=4)
        ttk.Entry(g, textvariable=self.v["d_wl_hi"], width=8, justify="right").grid(row=0, column=5, padx=2)
        ttk.Label(g, text="nm (both empty: the whole scan)", style="Hint.TLabel").grid(row=0, column=6, sticky="w")
        ttk.Checkbutton(tab, text="Check every scan as soon as it is saved", variable=self.auto).grid(
            row=2, column=0, sticky="w", pady=(4, 0))
        bar = ttk.Frame(tab)
        bar.grid(row=3, column=0, sticky="ew", pady=(6, 0))
        bar.columnconfigure(3, weight=1)
        ttk.Button(bar, text="Add scan files...", command=self.on_add).grid(row=0, column=0)
        ttk.Button(bar, text="Check all again", command=self.on_redo_all).grid(row=0, column=1, padx=6)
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
        cols = (("dips", "Dips", 46), ("peaks", "Drop peaks", 72), ("pairs", "Matched", 60),
                ("off", "Median peak - dip", 110), ("d1", "Det. 1 max", 74), ("d2", "Det. 2 max", 74),
                ("note", "Note", 120))
        self.all = ttk.Treeview(allf, columns=[c[0] for c in cols], height=12, selectmode="browse")
        self.all.heading("#0", text="Scan", anchor="w")
        self.all.column("#0", width=56, minwidth=40, stretch=False)
        for key, text, w in cols:
            self.all.heading(key, text=text, anchor="w")
            self.all.column(key, width=w, minwidth=36, anchor="w", stretch=key == "note")
        for tag, color in (("warn", AMBER), ("err", RED), ("dim", GREY), ("busy", BLUE)):
            self.all.tag_configure(tag, foreground=color)
        sb = ttk.Scrollbar(allf, command=self.all.yview)
        self.all.configure(yscrollcommand=sb.set)
        self.all.grid(row=0, column=0, sticky="nsew")
        sb.grid(row=0, column=1, sticky="ns")
        self.all.bind("<Double-1>", self._on_all_double)
        ttk.Label(allf, text="Double-click a scan to open its side tab. Median peak - dip is over the dips at least "
                             f"{sv.SHALLOW:.0%} deep (pm); near 0 = the two detectors line up.",
                  style="Hint.TLabel", wraplength=600, justify="left").grid(row=1, column=0, columnspan=2,
                                                                            sticky="w", pady=(4, 0))

    def _make_page(self, p: _Page) -> None:
        f = ttk.Frame(self.side, padding=6)
        f.columnconfigure(0, weight=1)
        w = p.w
        w["head"], w["sub"], w["warn"] = tk.StringVar(value=p.name), tk.StringVar(), tk.StringVar()
        top = ttk.Frame(f)
        top.grid(row=0, column=0, sticky="ew")
        top.columnconfigure(0, weight=1)
        ttk.Label(top, textvariable=w["head"], font=("TkDefaultFont", 10, "bold")).grid(row=0, column=0, sticky="w")
        w["btn_view"] = ttk.Button(top, text="Open in viewer", command=lambda: self.open_viewer(p.name),
                                   state="disabled")
        w["btn_view"].grid(row=0, column=1, padx=(6, 0))
        w["btn_save"] = ttk.Button(top, text="Save list...", command=lambda: self.save_list(p.name), state="disabled")
        w["btn_save"].grid(row=0, column=2, padx=(6, 0))
        ttk.Label(f, textvariable=w["sub"], style="Hint.TLabel", wraplength=600, justify="left").grid(
            row=1, column=0, sticky="w")
        ttk.Label(f, textvariable=w["warn"], foreground=AMBER, wraplength=600, justify="left").grid(
            row=2, column=0, sticky="w")
        if HAVE_MPL:
            fig = Figure(figsize=(6.2, 2.4), dpi=96)
            canvas = FigureCanvasTkAgg(fig, master=f)
            canvas.get_tk_widget().grid(row=3, column=0, sticky="ew", pady=(2, 0))
            canvas.mpl_connect("button_press_event", lambda ev, n=p.name: self._on_plot_click(n, ev))
            w["fig"], w["canvas"] = fig, canvas
        else:
            ttk.Label(f, text="Install matplotlib to see the plot here: py -3.12 -m pip install matplotlib",
                      style="Hint.TLabel").grid(row=3, column=0, sticky="w", pady=(8, 0))
        cols = (("n", "#", 34), ("dip", "Dip (nm)", 86), ("depth", "Depth", 52), ("width", "Width (pm)", 78),
                ("peak", "Drop peak (nm)", 112), ("mv", "Peak (mV)", 76), ("off", "Peak - dip (pm)", 110))
        tf = ttk.Frame(f)
        tf.grid(row=4, column=0, sticky="ew", pady=(4, 0))
        tf.columnconfigure(0, weight=1)
        t = ttk.Treeview(tf, columns=[c[0] for c in cols], show="headings", height=4, selectmode="browse")
        for key, text, wd in cols:
            t.heading(key, text=text, anchor="e" if key != "n" else "w")
            t.column(key, width=wd, minwidth=28, anchor="e" if key != "n" else "w", stretch=False)
        t.tag_configure("shallow", foreground=GREY)
        t.tag_configure("lone", foreground=AMBER)
        sb = ttk.Scrollbar(tf, command=t.yview)
        t.configure(yscrollcommand=sb.set)
        t.grid(row=0, column=0, sticky="ew")
        sb.grid(row=0, column=1, sticky="ns")
        t.bind("<Double-1>", lambda e, n=p.name: self._on_pair_double(n))
        w["tree"] = t
        ttk.Label(f, text="Grey: dip under 15 % deep (position less certain). Amber: no partner. Double-click a "
                          "line or the plot to open the viewer there.",
                  style="Hint.TLabel", wraplength=600, justify="left").grid(row=5, column=0, sticky="w")
        p.frame = f

    def _page(self, name: str) -> _Page:
        p = self.pages.get(name)
        if p is None:
            p = self.pages[name] = _Page(name)
            self._make_page(p)
            names = sorted(self.pages, key=rq.natural_name_key)
            pos = names.index(name) + 1
            if pos >= len(self.side.tabs()):
                self.side.add(p.frame, text=name)
            else:
                self.side.insert(pos, p.frame, text=name)
        return p

    @staticmethod
    def _short(p: _Page) -> str:
        if p.state == "queued":
            return "queued"
        if p.state == "working":
            return "checking..."
        if p.state == "note":
            return p.note.split(":")[0]
        if p.state != "done":
            return ""
        e = p.entry or {}
        if e.get("error"):
            return "error"
        m = e.get("median_pm")
        return f"{e.get('n_pairs', 0)} pairs" + (f" {m:+.0f} pm" if m is not None else "")

    def _refresh(self, p: _Page) -> None:
        short = self._short(p)
        self.side.tab(p.frame, text=f"{p.name}   {short}" if short else p.name)
        w, e = p.w, p.entry or {}
        where = str(p.path) if p.path else "not saved yet"
        t = w["tree"]
        t.delete(*t.get_children())
        w["warn"].set("")
        ok = p.state == "done" and not e.get("error")
        w["btn_save"].configure(state="normal" if ok and e.get("rows") else "disabled")
        w["btn_view"].configure(state="normal" if HAVE_MPL and p.path is not None and p.state != "waiting"
                                else "disabled")
        if p.state == "waiting":
            w["head"].set(f"{p.name}: waiting for its scan")
            w["sub"].set("")
        elif p.state == "queued":
            w["head"].set(f"{p.name}: waiting to be checked")
            w["sub"].set(where)
        elif p.state == "working":
            w["head"].set(f"{p.name}: checking...")
            w["sub"].set(where)
        elif p.state == "note":
            w["head"].set(f"{p.name}: {p.note}")
            w["sub"].set(where if p.path else "")
        elif e.get("error"):
            w["head"].set(f"{p.name}: could not be checked")
            w["sub"].set(f"{where}\n{e['error']}")
        else:
            m = e.get("median_pm")
            w["head"].set(f"{p.name}: {e['n_pairs']} matched" + (f", median peak - dip {m:+.1f} pm" if m is not None
                                                                  else ""))
            a, b = e["window"]
            how = "whole scan" if e.get("whole") else f"{a:.3f}-{b:.3f} nm"
            st = e.get("stats") or {}
            lev = "; ".join(f"det. {k} {s['min']:.3g} to {s['max']:.3g} V" for k, s in st.items() if s)
            w["sub"].set(f"{where}\nchecked {p.when} ({how}, {e['n']:,} rows; {lev})\n{e['summary']}")
            if e.get("warns"):
                w["warn"].set("; ".join(e["warns"]))
            for n, r in enumerate(e.get("rows") or [], start=1):
                d, pk = r["dip"], r["peak"]
                tag = "lone" if (d is None or pk is None) else "shallow" if r.get("shallow") else ""
                t.insert("", "end", iid=str(n - 1), values=(
                    n, f"{d['nm']:.4f}" if d else "-", f"{d['depth']:.0%}" if d else "-",
                    f"{d['fwhm_nm'] * 1000:.0f}" if d else "-", f"{pk['nm']:.4f}" if pk else "-",
                    f"{pk['height_v'] * 1000:.2f}" if pk else "-",
                    f"{r['dlam_pm']:+.1f}" if r["dlam_pm"] is not None else "-"), tags=(tag,) if tag else ())
        self._fill_all(p)
        if self.side.select() == str(p.frame):
            self._draw(p)
        self._update_status()

    def _fill_all(self, p: _Page) -> None:
        iid = p.name
        if self.all.exists(iid):
            self.all.delete(iid)
        idx = sorted(self.pages, key=rq.natural_name_key).index(p.name)
        e = p.entry or {}
        if p.state != "done":
            text = {"waiting": "waiting for its scan", "queued": "waiting to be checked", "working": "checking...",
                    "note": p.note}.get(p.state, "")
            self.all.insert("", idx, iid=iid, text=p.name, values=("", "", "", "", "", "", text),
                            tags=("busy",) if p.state in ("queued", "working") else ("dim",))
            return
        if e.get("error"):
            self.all.insert("", idx, iid=iid, text=p.name, values=("", "", "", "", "", "", "ERROR: " + e["error"]),
                            tags=("err",))
            return
        st = e.get("stats") or {}
        m = e.get("median_pm")
        warn = "; ".join(e.get("warns") or [])
        self.all.insert("", idx, iid=iid, text=p.name, values=(
            e["n_dips"], e["n_peaks"], e["n_pairs"], f"{m:+.1f} pm" if m is not None else "-",
            f"{st[1]['max']:.3g} V" if st.get(1) else "-", f"{st[2]['max']:.3g} V" if st.get(2) else "-", warn),
            tags=("warn",) if warn else ())

    def _draw(self, p: _Page) -> None:
        w = p.w
        if not HAVE_MPL or "fig" not in w or p.drawn == p.gen:
            return
        fig = w["fig"]
        fig.clear()
        e = p.entry or {}
        if p.state != "done" or e.get("error"):
            msg = {"waiting": "no scan yet", "queued": "waiting to be checked", "working": "checking...",
                   "note": p.note}.get(p.state, "nothing to show")
            fig.text(0.5, 0.5, msg, ha="center", va="center", color=GREY)
        else:
            names = self.det_names() or {}
            ax1 = fig.add_subplot(2, 1, 1)
            ax2 = fig.add_subplot(2, 1, 2, sharex=ax1)
            rows = e.get("rows") or []
            for k, ax in ((1, ax1), (2, ax2)):
                env = e["env"].get(k)
                if env is None:
                    ax.text(0.5, 0.5, f"detector {k} not in the file", transform=ax.transAxes, ha="center",
                            va="center", color=GREY, fontsize=8)
                else:
                    xb, lo, hi = env
                    ax.fill_between(xb, lo, hi, color=COLORS[k], linewidth=0.6, alpha=0.85)
                nm = names.get(k, "").strip()
                ax.set_ylabel(f"det. {k}" + (f"\n{nm}" if nm else "") + " (V)", fontsize=7, color=COLORS[k])
                ax.tick_params(labelsize=6.5)
                ax.grid(True, alpha=0.3)
            for r in rows:
                d, pk = r["dip"], r["peak"]
                if d is not None and pk is not None:
                    for ax in (ax1, ax2):
                        ax.axvline(d["nm"], color="black", lw=0.5, alpha=0.18, zorder=0)
                    ax1.plot([d["nm"]], [d["value"]], "v", ms=4, mfc="none", mec="black", mew=0.7)
                    ax2.plot([pk["nm"]], [pk["value"]], "^", ms=4, mfc="none", mec="black", mew=0.7)
                elif d is not None:
                    ax1.plot([d["nm"]], [d["value"]], "v", ms=4, mfc="none", mec=AMBER, mew=0.7)
                elif pk is not None:
                    ax2.plot([pk["nm"]], [pk["value"]], "^", ms=4, mfc="none", mec=AMBER, mew=0.7)
            if not e.get("whole"):
                for ax in (ax1, ax2):
                    ax.axvspan(*e["window"], color="#ffd166", alpha=0.12, zorder=0)
            ax1.tick_params(labelbottom=False)
            ax2.set_xlabel("wavelength (nm)", fontsize=7)
            ax2.xaxis.get_major_formatter().set_useOffset(False)
            ax1.set_title("black = matched dip / drop peak (lines: same wavelength), amber = no partner",
                          fontsize=7, color=GREY)
            try:
                fig.tight_layout(pad=0.4, h_pad=0.2)
            except Exception:                         # noqa: BLE001
                pass
        w["canvas"].draw_idle()
        p.drawn = p.gen

    def _on_side_tab(self) -> None:
        sel = self.side.select()
        for p in self.pages.values():
            if p.frame is not None and str(p.frame) == sel:
                self._draw(p)

    def _on_all_double(self, _e=None) -> None:
        sel = self.all.selection()
        p = self.pages.get(sel[0]) if sel else None
        if p is not None:
            self.side.select(p.frame)

    def _on_pair_double(self, name: str) -> None:
        p = self.pages.get(name)
        sel = p.w["tree"].selection() if p else ()
        if not sel or not p.entry:
            return
        r = p.entry["rows"][int(sel[0])]
        feats = [f for f in (r["dip"], r["peak"]) if f]
        c = feats[0]["nm"]
        half = max(0.15, 3 * max(f["fwhm_nm"] for f in feats))
        self.open_viewer(name, (c - half, c + half))

    def _on_plot_click(self, name: str, ev) -> None:
        if not ev.dblclick or ev.button != 1 or ev.inaxes is None or ev.xdata is None:
            return
        p = self.pages.get(name)
        if p is None or p.state != "done":
            return
        c = float(ev.xdata)
        self.open_viewer(name, (c - 0.5, c + 0.5))

    def _update_status(self) -> None:
        n_done = sum(1 for p in self.pages.values() if p.state == "done")
        parts = [f"{len(self.pages)} scan(s), {n_done} checked"]
        if self.busy_name:
            parts.append(f"checking {self.busy_name}" + (f", {self.pending} waiting" if self.pending else ""))
        self.status.set("; ".join(parts) + ("" if HAVE_MPL else "   (plots need matplotlib)"))

    # ------------------------------------------------------------- public --
    def settings(self) -> dict:
        return {**{k: v.get() for k, v in self.v.items()}, "d_auto": self.auto.get()}

    def prepare_row(self, names: List[str]) -> None:
        for n in names:
            p = self._page(n)
            p.gen += 1
            p.state, p.entry, p.path, p.note = "waiting", None, None, ""
            self._refresh(p)

    def mark(self, name: str, note: str) -> None:
        def apply():
            p = self._page(name)
            if p.state in ("queued", "working", "done") and p.path is not None:
                return
            p.gen += 1
            p.state, p.note = "note", note
            self._refresh(p)
        self.post(apply)

    def scan_saved(self, name: str, path: Path, result=None) -> None:
        """A scan was saved: check it (if automatic checking is on). result = the scan in memory (optional,
        saves reading the file back). Safe from any thread."""
        if result is not None:
            try:
                self._remember(str(path), sv.ViewData.from_result(result, name))
            except Exception:                         # noqa: BLE001 - the file is read instead
                pass

        def apply():
            p = self._page(name)
            p.path = Path(path)
            if not self.auto.get():
                p.gen += 1
                p.state, p.note, p.entry = "note", "saved, not checked (automatic checking is off: Check all again)", None
                self._refresh(p)
                return
            self._request(p)
        self.post(apply)

    # ------------------------------------------------------------ actions --
    def _options(self):
        def num(key, what):
            t = self.v[key].get().strip().replace(",", ".")
            if t == "":
                return None
            try:
                return float(t)
            except ValueError:
                raise ValueError(f"{what}: '{self.v[key].get()}' is not a number") from None
        md = num("d_mindepth", "Dip depth")
        if md is None or not 0.5 <= md <= 95:
            raise ValueError("Dip depth: enter a number between 0.5 and 95 (%)")
        lo, hi = num("d_wl_lo", "Wavelengths"), num("d_wl_hi", "Wavelengths")
        if (lo is None) != (hi is None):
            raise ValueError("Wavelengths: fill in both ends, or leave both empty for the whole scan")
        if lo is not None and hi <= lo:
            raise ValueError("Wavelengths: the second number must be larger")
        return lo, hi, md / 100.0

    def _request(self, p: _Page) -> None:
        try:
            lo, hi, md = self._options()
        except ValueError as e:
            p.gen += 1
            p.state, p.note = "note", f"not checked: {e}"
            self._refresh(p)
            self.log(f"Detectors: {p.name} not checked ({e}); fix it on the Detectors tab and press Check all again",
                     "err")
            return
        p.gen += 1
        p.state = "queued"
        self.pending += 1
        self._refresh(p)
        self.jobs.put((p.name, p.gen, str(p.path), lo, hi, md))

    def on_add(self) -> None:
        files = filedialog.askopenfilenames(title="Scan files to check",
                                            filetypes=[("Scan files", "*.csv"), ("All", "*.*")])
        for f in files:
            name = rq.scan_name(f)
            if name.lower().startswith("row_") or name in ("Q_results", "Q_summary") or name.endswith("_dips_peaks"):
                continue
            p = self._page(name)
            p.path = Path(f)
            self._request(p)

    def on_redo_all(self) -> None:
        for p in sorted(self.pages.values(), key=lambda q: rq.natural_name_key(q.name)):
            if p.path is not None and p.path.exists():
                self._request(p)

    def on_clear(self) -> None:
        for p in list(self.pages.values()):
            if p.state in ("queued", "working"):
                continue
            self.side.forget(p.frame)
            p.frame.destroy()
            if self.all.exists(p.name):
                self.all.delete(p.name)
            del self.pages[p.name]
        self.side.select(0)
        self._update_status()

    def _remember(self, key: str, data: sv.ViewData) -> None:
        with self._cache_lock:
            self._cache[key] = data
            self._cache.move_to_end(key)
            while len(self._cache) > CACHE_SCANS:
                self._cache.popitem(last=False)

    def _cached(self, key: str) -> Optional[sv.ViewData]:
        with self._cache_lock:
            d = self._cache.get(key)
            if d is not None:
                self._cache.move_to_end(key)
            return d

    def open_viewer(self, name: str, zoom: Optional[tuple] = None) -> None:
        """Open the scan in the viewer window (from memory if recent, else read from its file in a thread)."""
        p = self.pages.get(name)
        if p is None or p.path is None or not HAVE_MPL:
            return
        key = str(p.path)
        names = self.det_names() or {}

        def show(data: sv.ViewData) -> None:
            v = sv.ScanViewer(self.root, data, names)
            if zoom is not None:
                v.zoom_to(*zoom)
            self.log(f"Detectors: {name} opened in the viewer" + (f" at {zoom[0]:.3f}-{zoom[1]:.3f} nm" if zoom else ""),
                     "dim")
        data = self._cached(key)
        if data is not None:
            show(data)
            return
        if not p.path.exists():
            messagebox.showerror("Detectors", f"{p.path} is not there any more.", parent=self.root)
            return
        self.log(f"Detectors: reading {p.path.name} for the viewer...", "dim")

        def work():
            try:
                d = sv.ViewData.from_file(p.path)
                d.name = name
                self._remember(key, d)
                self.post(lambda: show(d))
            except Exception as e:                    # noqa: BLE001
                self.post(lambda: messagebox.showerror("Detectors", f"Could not read {p.path}:\n{e}",
                                                       parent=self.root))
        threading.Thread(target=work, daemon=True).start()

    def save_list(self, name: str) -> None:
        p = self.pages.get(name)
        if p is None or not p.entry or not p.entry.get("rows"):
            return
        path = filedialog.asksaveasfilename(
            parent=self.root, title="Save the matched dips / peaks", defaultextension=".csv",
            initialdir=str(p.path.parent) if p.path else str(HERE), initialfile=f"{name}_dips_peaks.csv",
            filetypes=[("CSV", "*.csv"), ("All", "*.*")])
        if not path:
            return
        try:
            meta = sv.ViewData(np.zeros(2), [None, None], None, name)
            sv.save_rows_csv(path, p.entry["rows"], meta, p.entry["summary"])
            self.log(f"Detectors: {name}: list saved to {path}")
        except OSError as e:
            messagebox.showerror("Detectors", f"Could not save {path}:\n{e}", parent=self.root)

    # ------------------------------------------------------------- worker --
    def _dispatch(self) -> None:
        while not self._closing:
            try:
                job = self.jobs.get(timeout=0.5)
            except queue.Empty:
                continue
            if job is None:
                break
            name, gen, path, lo, hi, md = job
            self.busy_name = name
            self.post(lambda n=name, g=gen: self._started(n, g))
            t0 = time.monotonic()
            try:
                data = self._cached(path)
                if data is None:
                    data = sv.ViewData.from_file(path)
                    data.name = name
                    self._remember(path, data)
                entry = analyse(data, lo, hi, md)
            except ValueError as e:                   # e.g. the window is outside this scan: say so, no traceback
                if self._closing:
                    break
                entry = dict(error=str(e))
            except Exception as e:                    # noqa: BLE001
                if self._closing:
                    break
                entry = dict(error=f"{e.__class__.__name__}: {e}")
                try:
                    with open(HERE / "ln_gui.log", "a", encoding="utf-8") as f:
                        f.write(traceback.format_exc())
                except OSError:
                    pass
            dt = time.monotonic() - t0
            if entry.get("error"):
                self.log(f"Detectors: {name}: ERROR {entry['error']}", "err")
            else:
                m = entry["median_pm"]
                self.log(f"Detectors: {name}: {entry['n_dips']} dips, {entry['n_peaks']} drop peaks, "
                         f"{entry['n_pairs']} matched" + (f", median peak - dip {m:+.1f} pm" if m is not None else "")
                         + (f"; {'; '.join(entry['warns'])}" if entry["warns"] else "") + f"  [{dt:.1f} s]")
            self.post(lambda n=name, g=gen, e=entry: self._finished(n, g, e))
            self.busy_name = ""

    def _started(self, name: str, gen: int) -> None:
        p = self.pages.get(name)
        self.pending = max(0, self.pending - 1)
        if p is not None and p.gen == gen:
            p.state = "working"
            self._refresh(p)

    def _finished(self, name: str, gen: int, entry: dict) -> None:
        p = self.pages.get(name)
        if p is None or p.gen != gen:
            self._update_status()
            return
        p.entry, p.state, p.when = entry, "done", datetime.now().strftime("%H:%M:%S")
        p.gen += 1
        self._refresh(p)

    def close(self) -> None:
        self._closing = True
        self.jobs.put(None)