"""
The chip map of chip_auto.py: the layout with every device, drawn with matplotlib inside the window.

  * grey outlines: the layout's waveguides; dark outline: the die
  * circles at each device's input grating: hollow = not selected, blue = selected for the scan,
    green = scanned, red = damaged / failed, amber = stopped / not scanned
  * orange stars: calibration devices; red box: the picked device; dashed blue: a run's area
  * the fibre array (4 dots, fibre 2 = the input filled); on the picked device its input grating (magenta ring)
    and the gratings its output is measured on (green rings)
  * device names coloured by their number of rings: teal = odd (output fibres 1 + 3), purple = even (3 + 4)
Click picks a device; Ctrl-click, Shift-click or a double-click also adds it to the scan or removes it.

Speed: the layout (thousands of outlines, the names) is drawn only when it changes or the window is resized,
then kept as a picture; markers (dots, boxes, the fibre) are drawn over that picture ("blitting"), so hovering,
picking and stage moves cost a few ms instead of a full redraw (~150 ms with a large GDS).
"""
from __future__ import annotations

import math
import tkinter as tk
from tkinter import ttk
from typing import Callable, Dict, Optional, Sequence, Tuple

import numpy as np

import ln_gds as g

try:
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    from matplotlib.collections import LineCollection
    from matplotlib.figure import Figure
    from matplotlib.patches import Rectangle
    HAVE_MPL = True
except ImportError:
    HAVE_MPL = False

import chip_theme as T

GREY, RED, AMBER, BLUE, GREEN, ORANGE, MAGENTA = T.FAINT, T.RED, T.AMBER, T.ACCENT, T.GREEN, T.ORANGE, T.MAGENTA
ODD_COLOR, EVEN_COLOR = T.TEAL, T.PURPLE
PARITY_COLOR = {"odd": ODD_COLOR, "even": EVEN_COLOR}
STATUS_COLOR = {"scanned": GREEN, "saving": BLUE, "running": BLUE, "damaged": RED, "not optimized": RED,
                "error": RED, "stopped": AMBER, "not scanned": AMBER}


class ChipMap:
    def __init__(self, parent: tk.Misc, on_click: Callable[[int, bool], None],
                 on_hover: Callable[[Optional[int]], None]):
        """on_click(device index, toggle) and on_hover(device index or None) are called on the Tk thread."""
        self.on_click, self.on_hover = on_click, on_hover
        self.layout: Optional[g.Layout] = None
        self._art: Optional[dict] = None
        self._hover: Optional[int] = None
        self._bg = None                           # the layout without the markers, as drawn last (blitting)
        if not HAVE_MPL:
            self.widget = ttk.Label(parent, text="Install matplotlib to see the chip map:\n"
                                                 "py -3.12 -m pip install matplotlib", justify="center")
            self.fig = self.ax = self.canvas = None
            return
        self.fig = Figure(figsize=(6.0, 4.5), dpi=96)
        self.fig.patch.set_facecolor("#ffffff")
        self.ax = self.fig.add_axes([0.075, 0.07, 0.91, 0.91])
        self.canvas = FigureCanvasTkAgg(self.fig, master=parent)
        self.widget = self.canvas.get_tk_widget()
        self.widget.configure(highlightthickness=0)
        self.canvas.mpl_connect("button_press_event", self._click)
        self.canvas.mpl_connect("motion_notify_event", self._motion)
        self.canvas.mpl_connect("draw_event", self._on_draw)
        self.show_message("Load the chip's GDS file (step 1)")

    # ----------------------------------------------------------------- drawing --
    def show_message(self, text: str) -> None:
        self.layout, self._art, self._bg = None, None, None
        if self.ax is None:
            return
        ax = self.ax
        ax.clear()
        ax.set_xticks([])
        ax.set_yticks([])
        for sp in ax.spines.values():
            sp.set_color("#dadce0")
        ax.text(0.5, 0.5, text, ha="center", va="center", color=GREY, fontsize=11, transform=ax.transAxes)
        self.canvas.draw_idle()

    def draw_layout(self, lay: g.Layout) -> None:
        self.layout, self._bg = lay, None
        if self.ax is None:
            return
        ax = self.ax
        ax.clear()
        ax.add_collection(LineCollection([np.vstack([p, p[:1]]) for p in lay.draw], colors="#c3c8ce",
                                         linewidths=0.4, zorder=1))
        if lay.frame:
            ax.add_collection(LineCollection([np.vstack([p, p[:1]]) for p in lay.frame], colors="#5f6368",
                                             linewidths=1.0, zorder=1))
        for d in lay.devices:
            ax.text(d.center[0], d.center[1], d.name, ha="center", va="center", fontsize=8,
                    color=PARITY_COLOR.get(d.parity, "#202124"), fontweight="bold" if d.parity else "normal",
                    zorder=2, bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.8))
        refs = np.array([d.ref for d in lay.devices])
        sc = ax.scatter(refs[:, 0], refs[:, 1], s=30, marker="o", facecolors="none", edgecolors=GREY,
                        linewidths=1.0, zorder=3)
        cal = ax.scatter([], [], s=150, marker="*", color=ORANGE, edgecolors="#7a3b00", linewidths=0.6, zorder=5)
        cur = Rectangle((0, 0), 0, 0, fill=False, ec=RED, lw=1.6, zorder=4, visible=False)
        hov = Rectangle((0, 0), 0, 0, fill=False, ec="#9aa0a6", lw=1.0, ls=":", zorder=4, visible=False)
        area = Rectangle((0, 0), 0, 0, fill=False, ec=BLUE, lw=1.2, ls="--", zorder=4, visible=False)
        for r in (cur, hov, area):
            ax.add_patch(r)
        ports_in = ax.scatter([], [], s=90, marker="o", facecolors="none", edgecolors=MAGENTA, linewidths=1.8, zorder=5)
        ports_out = ax.scatter([], [], s=90, marker="o", facecolors="none", edgecolors=GREEN, linewidths=1.8, zorder=5)
        array_ = ax.scatter([], [], s=26, marker="o", facecolors="white", edgecolors=MAGENTA, linewidths=1.3, zorder=6)
        fibre, = ax.plot([], [], ls="none", marker="o", ms=6.5, mew=1.3, mfc=MAGENTA, mec="white", zorder=7)
        pts = list(lay.draw) + list(lay.frame)
        allp = np.vstack(pts) if pts else refs
        (x0, y0), (x1, y1) = allp.min(axis=0), allp.max(axis=0)
        pad = 0.02 * max(x1 - x0, y1 - y0)
        ax.set_xlim(x0 - pad, x1 + pad)
        ax.set_ylim(y0 - pad, y1 + pad)
        ax.set_aspect("equal", adjustable="box")
        ax.tick_params(labelsize=7, length=2, pad=1, colors="#5f6368")
        ax.set_xlabel("layout x, y (µm)", fontsize=7.5, labelpad=1, color="#5f6368")
        for sp in ax.spines.values():
            sp.set_color("#dadce0")
        qtext = ax.text(0.01, 0.99, "", transform=ax.transAxes, ha="left", va="top", fontsize=8, color="#202124",
                        zorder=9, visible=False, bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="#dadce0"))
        self._art = dict(sc=sc, cal=cal, cur=cur, hov=hov, area=area, fibre=fibre, array=array_, pin=ports_in,
                         pout=ports_out, qtext=qtext)
        for art in self._art.values():           # markers: drawn over the kept picture of the layout
            art.set_animated(True)
        self.canvas.draw_idle()

    def update(self, selected: set, results: Dict[str, str], cal_names: Sequence[str], current: Optional[int],
               run_area: Optional[g.Area], fibre: Optional[Tuple[float, float]],
               qvals: Optional[Dict[str, float]] = None, qname: str = "Q") -> None:
        """qvals (device name -> Q): colour the devices by it instead of by selection / status."""
        a, lay = self._art, self.layout
        if a is None or lay is None:
            return
        faces, edges, sizes = [], [], []
        if qvals:
            import matplotlib
            cmap = matplotlib.colormaps["viridis"]
            lo, hi = math.log10(min(qvals.values())), math.log10(max(qvals.values()))
            span = max(hi - lo, 1e-9)
        for i, d in enumerate(lay.devices):
            if qvals:
                q = qvals.get(d.name)
                col = matplotlib.colors.to_hex(cmap((math.log10(q) - lo) / span)) if q else None
                faces.append(col or "none")
                edges.append(col or "#c3c8ce")
                sizes.append(70 if col else 24)
                continue
            col = STATUS_COLOR.get(results.get(d.name, ""))
            sel = i in selected
            faces.append(col or (BLUE if sel else "none"))
            edges.append(col or (BLUE if sel else GREY))
            sizes.append(48 if (sel or col) else 30)
        if qvals:
            a["qtext"].set_text(f"{qname}:  low {10 ** lo:.2e}  (dark)  →  high {10 ** hi:.2e}  (yellow)")
        a["qtext"].set_visible(bool(qvals))
        a["sc"].set_facecolors(faces)
        a["sc"].set_edgecolors(edges)
        a["sc"].set_sizes(sizes)
        names = lay.by_name()
        cal = [names[n].ref for n in cal_names if n in names]
        a["cal"].set_offsets(np.array(cal) if cal else np.empty((0, 2)))
        self._box(a["cur"], current)
        self._box(a["hov"], self._hover if self._hover != current else None)
        if run_area is not None:
            a["area"].set_bounds(run_area.x0, run_area.y0, run_area.x1 - run_area.x0, run_area.y1 - run_area.y0)
        a["area"].set_visible(run_area is not None)
        a["fibre"].set_data(*(([fibre[0]], [fibre[1]]) if fibre is not None else ([], [])))
        arr = ([(fibre[0] + (k - g.INPUT_FIBRE) * g.FIBRE_PITCH_UM, fibre[1]) for k in range(1, g.N_FIBRES + 1)
                if k != g.INPUT_FIBRE] if fibre is not None else [])
        a["array"].set_offsets(np.array(arr) if arr else np.empty((0, 2)))
        d = lay.devices[current] if current is not None else None
        a["pin"].set_offsets(np.array([d.ref]) if d is not None else np.empty((0, 2)))
        outs = [d.fibre_xy(k) for k in (d.outputs or ())] if d is not None else []
        a["pout"].set_offsets(np.array(outs) if outs else np.empty((0, 2)))
        self._blit()

    # ------------------------------------------------------------ blitting --
    def _markers(self) -> list:
        a = self._art or {}
        return sorted(a.values(), key=lambda art: art.get_zorder())

    def _on_draw(self, _ev=None) -> None:
        """After every full draw (layout loaded, window resized): keep the picture, then add the markers."""
        if self._art is None or self.ax is None:
            self._bg = None
            return
        self._bg = (self.canvas.copy_from_bbox(self.fig.bbox), tuple(self.fig.bbox.size))
        for art in self._markers():
            self.ax.draw_artist(art)
        # (the full draw puts this on screen itself)

    def _blit(self) -> None:
        """Markers changed: the kept picture + the markers, without drawing the layout again."""
        if self._art is None or self.ax is None:
            return
        if self._bg is None or self._bg[1] != tuple(self.fig.bbox.size):
            self._bg = None
            self.canvas.draw_idle()                  # first draw / after a resize: _on_draw adds the markers
            return
        try:
            self.canvas.restore_region(self._bg[0])
            for art in self._markers():
                self.ax.draw_artist(art)
            self.canvas.blit(self.fig.bbox)
        except Exception:                            # noqa: BLE001 - e.g. the size just changed: draw it all
            self._bg = None
            self.canvas.draw_idle()

    def _box(self, rect, i: Optional[int]) -> None:
        if i is None or self.layout is None:
            rect.set_visible(False)
            return
        b, m = self.layout.devices[i].bbox, 40.0
        rect.set_bounds(b[0] - m, b[1] - m, b[2] - b[0] + 2 * m, b[3] - b[1] + 2 * m)
        rect.set_visible(True)

    # ------------------------------------------------------------- mouse --
    def device_at(self, x: float, y: float) -> Optional[int]:
        best, best_d = None, None
        for i, d in enumerate(self.layout.devices):
            b = d.bbox
            if b[0] - 30 <= x <= b[2] + 30 and b[1] - 30 <= y <= b[3] + 30:
                dist = math.hypot(x - d.center[0], y - d.center[1])
                if best_d is None or dist < best_d:
                    best, best_d = i, dist
        return best

    def _click(self, ev) -> None:
        if self.layout is None or ev.inaxes is not self.ax or ev.xdata is None:
            return
        i = self.device_at(ev.xdata, ev.ydata)
        if i is None:
            return
        mods = set(getattr(ev, "modifiers", None) or ())
        key = (ev.key or "").lower()
        toggle = bool(ev.dblclick or mods & {"ctrl", "shift", "control"}
                      or any(k in key for k in ("shift", "control", "ctrl")))
        self.on_click(i, toggle)

    def _motion(self, ev) -> None:
        if self.layout is None:
            return
        i = None
        if ev.inaxes is self.ax and ev.xdata is not None:
            i = self.device_at(ev.xdata, ev.ydata)
        if i != self._hover:
            self._hover = i
            self.on_hover(i)
