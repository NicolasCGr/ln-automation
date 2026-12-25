"""
Layout window of chip_auto.py: the chip's GDS layout in its own window, to zoom into and measure.

  * mouse wheel (or + / -): zoom around the pointer; Fit (F) shows the whole chip. Zoomed in, the shapes are
    drawn with every point of the GDS.
  * Pan mode: drag to move the view. Right or middle drag pans in any mode.
  * Ruler mode (R): drag from one point to another, or click a start and click an end. The ends snap to the
    nearest grating or device centre (unless "Snap" is off). Rulers stay, listed on the right, until deleted.
  * "Between devices": the distance between two devices' input gratings in one click.
  * names coloured by their rings (teal = odd -> output fibres 1 + 3, purple = even -> 3 + 4); the input
    grating of every device is a magenta ring, its output gratings green rings.
  * double-click a device (Pan mode) to pick it in the main window.
"""
from __future__ import annotations

import math
import tkinter as tk
from tkinter import ttk
from typing import Callable, List, Optional

import numpy as np

import chip_theme as T
import ln_gds as g

try:
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    from matplotlib.collections import LineCollection, PolyCollection
    from matplotlib.figure import Figure
    from matplotlib.patches import Rectangle
    HAVE_MPL = True
except ImportError:                                   # the main window says how to install it
    HAVE_MPL = False

DETAIL_SPAN_UM = 2500.0     # views narrower than this draw every point of the shapes in view
SNAP_PX = 14                # ruler ends snap to a grating / centre this close (screen pixels)
MIN_SPAN_UM = 4.0
FILL, EDGE = "#c9d6ff", "#5b74d6"
RULER = "#f76707"


def nice_length(span: float) -> float:
    """A round length (1, 2 or 5 x 10^n) about a fifth of `span`."""
    target = span / 5
    e = 10 ** math.floor(math.log10(target))
    return min((m * e for m in (1, 2, 5, 10)), key=lambda v: abs(v - target))


def fmt_um(v: float) -> str:
    return f"{v:,.1f} µm" if abs(v) < 10000 else f"{v / 1000:,.3f} mm"


class LayoutWindow:
    def __init__(self, master: tk.Misc, layout: g.Layout, state_fn: Optional[Callable[[], dict]] = None,
                 on_pick: Optional[Callable[[int], None]] = None):
        """state_fn() -> dict(fibre=(x, y) of fibre 2 on the layout or None, current=device index or None);
        on_pick(device index) when a device is double-clicked."""
        self.lay, self.state_fn, self.on_pick = layout, state_fn, on_pick
        self.rulers: List[dict] = []
        self._drag = None
        self._pending = None          # ruler: start point after a click (waiting for the end click)
        self._live = None             # artists of the ruler being drawn
        self._detail_key = None
        self._state = None
        self._bg = None               # the view without the moving markers (blitting, see _blit)
        self._base_key = None         # which outlines are drawn (only those near the view)
        self._labels: list = []       # (text artist, x, y) of the device names
        w = self.w = tk.Toplevel(master)
        w.title(f"Chip layout  -  {layout.path.name}")
        w.geometry("1220x840")
        w.minsize(860, 600)
        w.configure(bg=T.BG)
        self.mode = tk.StringVar(value="pan")
        self.snap = tk.BooleanVar(value=True)
        self.readout = tk.StringVar(value="")
        self._build()
        if HAVE_MPL:
            self._draw()
            self.fit()
            if state_fn is not None:
                self._tick()

    # ------------------------------------------------------------------ UI --
    def _build(self) -> None:
        w = self.w
        outer = ttk.Frame(w, padding=12, style="App.TFrame")
        outer.pack(fill="both", expand=True)
        outer.columnconfigure(0, weight=1)
        outer.rowconfigure(1, weight=1)

        bar = ttk.Frame(outer, style="Card.TFrame", padding=(10, 8))
        bar.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 10))
        bar.columnconfigure(9, weight=1)
        ttk.Button(bar, text="Fit", width=6, command=self.fit).grid(row=0, column=0)
        ttk.Button(bar, text="+", width=3, command=lambda: self.zoom(1 / 1.6)).grid(row=0, column=1, padx=(6, 0))
        ttk.Button(bar, text="−", width=3, command=lambda: self.zoom(1.6)).grid(row=0, column=2, padx=(4, 0))
        ttk.Separator(bar, orient="vertical").grid(row=0, column=3, sticky="ns", padx=12)
        for k, (val, text) in enumerate((("pan", "Pan"), ("ruler", "Ruler"))):
            ttk.Radiobutton(bar, text=text, value=val, variable=self.mode, style="Toggle.TRadiobutton",
                            command=self._mode_changed).grid(row=0, column=4 + k, padx=(0 if k == 0 else 4, 0))
        ttk.Checkbutton(bar, text="Snap to gratings", variable=self.snap).grid(row=0, column=6, padx=(14, 0))
        ttk.Button(bar, text="Clear rulers", command=self.clear_rulers).grid(row=0, column=7, padx=(14, 0))
        ttk.Label(bar, textvariable=self.readout, style="CardMono.TLabel", anchor="e").grid(
            row=0, column=9, sticky="e")

        plot = ttk.Frame(outer, style="Card.TFrame", padding=4)
        plot.grid(row=1, column=0, sticky="nsew")
        plot.columnconfigure(0, weight=1)
        plot.rowconfigure(0, weight=1)
        if not HAVE_MPL:
            ttk.Label(plot, text="Install matplotlib to see the layout:  py -3.12 -m pip install matplotlib",
                      style="Card.TLabel").grid(row=0, column=0)
            self.fig = self.ax = self.canvas = None
        else:
            self.fig = Figure(figsize=(8, 6), dpi=96)
            self.fig.patch.set_facecolor(T.SURFACE)
            self.ax = self.fig.add_axes([0.055, 0.05, 0.935, 0.94])
            self.canvas = FigureCanvasTkAgg(self.fig, master=plot)
            cw = self.canvas.get_tk_widget()
            cw.configure(highlightthickness=0, bg=T.SURFACE)
            cw.grid(row=0, column=0, sticky="nsew")
            for ev, fn in (("scroll_event", self._scroll), ("button_press_event", self._press),
                           ("button_release_event", self._release), ("motion_notify_event", self._motion),
                           ("resize_event", lambda e: self._after_view(resized=True)), ("draw_event", self._on_draw)):
                self.canvas.mpl_connect(ev, fn)

        side = ttk.Frame(outer, style="Card.TFrame", padding=(12, 10))
        side.grid(row=1, column=1, sticky="ns", padx=(10, 0))
        side.rowconfigure(1, weight=1)
        ttk.Label(side, text="Rulers", style="CardHead.TLabel").grid(row=0, column=0, sticky="w")
        cols = (("n", "#", 26), ("what", "From → to", 190), ("len", "Length", 86), ("dx", "dx", 64), ("dy", "dy", 64))
        self.tree = ttk.Treeview(side, columns=[c[0] for c in cols], show="headings", height=14, selectmode="browse")
        for key, text, wd in cols:
            self.tree.heading(key, text=text, anchor="w")
            self.tree.column(key, width=wd, minwidth=24, anchor="w", stretch=key == "what")
        self.tree.grid(row=1, column=0, sticky="nsew", pady=(6, 0))
        self.tree.bind("<<TreeviewSelect>>", lambda e: self._highlight())
        rb = ttk.Frame(side, style="Card.TFrame")
        rb.grid(row=2, column=0, sticky="w", pady=(6, 0))
        ttk.Button(rb, text="Delete", command=self.delete_ruler).grid(row=0, column=0)
        ttk.Button(rb, text="Show it", command=self.show_ruler).grid(row=0, column=1, padx=(6, 0))

        ttk.Label(side, text="Between devices (input gratings)", style="CardHead.TLabel").grid(
            row=3, column=0, sticky="w", pady=(16, 0))
        names = [d.name for d in self.lay.devices]
        dv = ttk.Frame(side, style="Card.TFrame")
        dv.grid(row=4, column=0, sticky="w", pady=(6, 0))
        self.dev_a = tk.StringVar(value=names[0])
        self.dev_b = tk.StringVar(value=names[min(1, len(names) - 1)])
        ttk.Combobox(dv, textvariable=self.dev_a, values=names, width=7, state="readonly").grid(row=0, column=0)
        ttk.Label(dv, text="to", style="Card.TLabel").grid(row=0, column=1, padx=6)
        ttk.Combobox(dv, textvariable=self.dev_b, values=names, width=7, state="readonly").grid(row=0, column=2)
        ttk.Button(dv, text="Measure", style="Accent.TButton", command=self.measure_devices).grid(
            row=0, column=3, padx=(8, 0))

        hint = ("Wheel: zoom   ·   drag: pan (right-drag in any mode)\n"
                "Ruler: drag, or click start then end; Esc cancels\n"
                "Keys: F fit, + / − zoom, R ruler, P pan, Del delete\n"
                "Double-click a device (Pan) to pick it in the main window")
        ttk.Label(side, text=hint, style="CardHint.TLabel", justify="left").grid(row=5, column=0, sticky="w",
                                                                                pady=(16, 0))
        leg = tk.Canvas(side, height=58, width=300, bg=T.SURFACE, highlightthickness=0)
        leg.grid(row=6, column=0, sticky="w", pady=(12, 0))
        f = (T.family(), 9)
        leg.create_oval(4, 6, 16, 18, outline=T.MAGENTA, width=2)
        leg.create_text(22, 12, text="input grating (fibre 2)", anchor="w", font=f, fill=T.INK)
        leg.create_oval(160, 6, 172, 18, outline=T.GREEN, width=2)
        leg.create_text(178, 12, text="output gratings", anchor="w", font=f, fill=T.INK)
        leg.create_text(4, 36, text="A0", anchor="w", font=(T.family(), 9, "bold"), fill=T.TEAL)
        leg.create_text(26, 36, text="odd rings: 1 + 3", anchor="w", font=f, fill=T.INK)
        leg.create_text(160, 36, text="C0", anchor="w", font=(T.family(), 9, "bold"), fill=T.PURPLE)
        leg.create_text(182, 36, text="even rings: 3 + 4", anchor="w", font=f, fill=T.INK)

        for key, fn in (("<KeyPress-f>", lambda e: self.fit()), ("<KeyPress-plus>", lambda e: self.zoom(1 / 1.6)),
                        ("<KeyPress-equal>", lambda e: self.zoom(1 / 1.6)), ("<KeyPress-minus>", lambda e: self.zoom(1.6)),
                        ("<KeyPress-r>", lambda e: self._set_mode("ruler")), ("<KeyPress-p>", lambda e: self._set_mode("pan")),
                        ("<Escape>", lambda e: self._cancel_live()), ("<Delete>", lambda e: self.delete_ruler())):
            w.bind(key, fn)

    # -------------------------------------------------------------- drawing --
    def _draw(self) -> None:
        lay, ax = self.lay, self.ax
        ax.clear()
        ax.set_facecolor("#fbfcff")
        self.base = PolyCollection([p for p in lay.draw], facecolors=FILL, edgecolors=EDGE, linewidths=0.4, zorder=1)
        ax.add_collection(self.base)
        self._base_polys = list(lay.draw)
        self._base_bb = (np.array([[p[:, 0].min(), p[:, 1].min(), p[:, 0].max(), p[:, 1].max()] for p in lay.draw])
                         if lay.draw else np.empty((0, 4)))
        self._base_key, self._bg, self._labels = "all", None, []
        self.detail = PolyCollection([], facecolors=FILL, edgecolors=EDGE, linewidths=0.6, zorder=2)
        ax.add_collection(self.detail)
        if lay.frame:
            ax.add_collection(LineCollection([np.vstack([p, p[:1]]) for p in lay.frame], colors="#5f6878",
                                             linewidths=1.0, zorder=1))
        # every point of the shapes, for zoomed-in views
        self._full = [p for p in lay.full if len(p) > g.DRAW_MAX_POINTS] if lay.full else []
        self._full_bb = (np.array([[p[:, 0].min(), p[:, 1].min(), p[:, 0].max(), p[:, 1].max()] for p in self._full])
                         if self._full else np.empty((0, 4)))
        tips, ins, outs = [], [], []
        self.snaps = []                                   # (x, y, label)
        for d in lay.devices:
            for k, t in enumerate(d.tips):
                tips.append(t)
                fibre = k - d.input_index + g.INPUT_FIBRE           # the fibre that sits on this grating
                role = "input" if k == d.input_index else ("output" if fibre in (d.outputs or ()) else "")
                self.snaps.append((t[0], t[1], f"{d.name} grating {k + 1}" + (f" ({role})" if role else "")))
            ins.append(d.ref)
            outs.extend(d.fibre_xy(k) for k in (d.outputs or ()))
            self.snaps.append((d.center[0], d.center[1], f"{d.name} centre"))
            self._labels.append((ax.text(d.center[0], d.center[1], d.name, ha="center", va="center", fontsize=8.5,
                                         zorder=6, color={"odd": T.TEAL, "even": T.PURPLE}.get(d.parity, T.INK),
                                         fontweight="bold",
                                         bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.85)),
                                 d.center[0], d.center[1]))
        self._snap_xy = np.array([(x, y) for x, y, _ in self.snaps])
        ax.scatter(*np.array(tips).T, s=10, color="#8a93a6", zorder=3, linewidths=0)
        ax.scatter(*np.array(ins).T, s=60, facecolors="none", edgecolors=T.MAGENTA, linewidths=1.5, zorder=4)
        if outs:
            ax.scatter(*np.array(outs).T, s=60, facecolors="none", edgecolors=T.GREEN, linewidths=1.5, zorder=4)
        self.cur_box = Rectangle((0, 0), 0, 0, fill=False, ec=T.RED, lw=1.6, zorder=5, visible=False)
        ax.add_patch(self.cur_box)
        self.array_art = ax.scatter([], [], s=34, facecolors="white", edgecolors=T.MAGENTA, linewidths=1.4, zorder=8)
        self.fibre_art, = ax.plot([], [], ls="none", marker="o", ms=7, mfc=T.MAGENTA, mec="white", zorder=9)
        for art in (self.cur_box, self.array_art, self.fibre_art):     # moving markers: drawn over the kept view
            art.set_animated(True)
        self.scale_art = []
        ax.set_aspect("auto")                             # equal scale kept by _set_view (µm per pixel)
        ax.tick_params(labelsize=7.5, colors=T.MUTED, length=2)
        for sp in ax.spines.values():
            sp.set_color(T.BORDER)
        ax.grid(True, color="#e8ecf4", lw=0.6, zorder=0)
        allp = np.vstack(list(lay.draw) + list(lay.frame))
        (x0, y0), (x1, y1) = allp.min(axis=0), allp.max(axis=0)
        pad = 0.03 * max(x1 - x0, y1 - y0)
        self.home = (x0 - pad, x1 + pad, y0 - pad, y1 + pad)

    def _px(self) -> tuple:
        return max(self.ax.bbox.width, 1.0), max(self.ax.bbox.height, 1.0)

    def _set_view(self, cx: float, cy: float, upp: float) -> None:
        """Centre (cx, cy) and µm per screen pixel, the same along x and y (true shapes)."""
        self._fitted = False
        self._bg = None                               # the kept view is out of date until the next full draw
        w, h = self._px()
        self._c, self._upp = (cx, cy), upp
        self.ax.set_xlim(cx - upp * w / 2, cx + upp * w / 2)
        self.ax.set_ylim(cy - upp * h / 2, cy + upp * h / 2)

    def fit(self) -> None:
        if self.ax is None:
            return
        x0, x1, y0, y1 = self.home
        w, h = self._px()
        self._set_view((x0 + x1) / 2, (y0 + y1) / 2, max((x1 - x0) / w, (y1 - y0) / h))
        self._fitted = True                             # a resize re-fits until the view is zoomed or moved
        self._after_view()

    def fit_box(self, x0: float, x1: float, y0: float, y1: float) -> None:
        w, h = self._px()
        self._set_view((x0 + x1) / 2, (y0 + y1) / 2, max((x1 - x0) / w, (y1 - y0) / h, MIN_SPAN_UM / w))
        self._after_view()

    def zoom(self, factor: float, cx: Optional[float] = None, cy: Optional[float] = None) -> None:
        """factor < 1 zooms in; the point (cx, cy) stays where it is on the screen."""
        if self.ax is None:
            return
        (ox, oy), upp = self._c, self._upp
        if cx is None:
            cx, cy = ox, oy
        w, _h = self._px()
        big = 3 * max(self.home[1] - self.home[0], self.home[3] - self.home[2])
        if not MIN_SPAN_UM <= upp * factor * w <= big:
            return
        self._set_view(cx + (ox - cx) * factor, cy + (oy - cy) * factor, upp * factor)
        self._after_view()

    def view(self) -> tuple:
        x0, x1 = self.ax.get_xlim()
        y0, y1 = self.ax.get_ylim()
        return x0, x1, y0, y1

    def _after_view(self, resized: bool = False) -> None:
        """Every-point shapes when zoomed in, the scale bar, then redraw."""
        if self.ax is None:
            return
        if resized and getattr(self, "_upp", None):
            if getattr(self, "_fitted", False):
                return self.fit()
            self._set_view(*self._c, self._upp)
        self._cull()
        x0, x1, y0, y1 = self.view()
        if x1 - x0 < DETAIL_SPAN_UM and len(self._full_bb):
            bb = self._full_bb
            sel = np.flatnonzero((bb[:, 2] >= x0) & (bb[:, 0] <= x1) & (bb[:, 3] >= y0) & (bb[:, 1] <= y1))
            key = tuple(sel.tolist())
            if key != self._detail_key:
                self.detail.set_verts([self._full[i] for i in sel])
                self._detail_key = key
        elif self._detail_key:
            self.detail.set_verts([])
            self._detail_key = None
        for a in self.scale_art:
            a.remove()
        L = nice_length(x1 - x0)
        bx, by = x0 + 0.04 * (x1 - x0), y0 + 0.05 * (y1 - y0)
        self.scale_art = [
            self.ax.plot([bx, bx + L], [by, by], color=T.INK, lw=3, solid_capstyle="butt", zorder=10)[0],
            self.ax.text(bx + L / 2, by + 0.015 * (y1 - y0), fmt_um(L).replace(".0 µm", " µm"), ha="center",
                         va="bottom", fontsize=8, color=T.INK, zorder=10,
                         bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="none", alpha=0.85))]
        self.canvas.draw_idle()

    # ---------------------------------------------------------------- speed --
    def _cull(self) -> None:
        """Only the outlines and names near the view are drawn (a large GDS has ~6000 shapes; zoomed in to a few
        devices, most of them are off screen but still cost drawing time). Margin: half a view on each side."""
        if not len(self._base_bb):
            return
        x0, x1, y0, y1 = self.view()
        mx, my = 0.5 * (x1 - x0), 0.5 * (y1 - y0)
        X0, X1, Y0, Y1 = x0 - mx, x1 + mx, y0 - my, y1 + my
        bb = self._base_bb
        sel = np.flatnonzero((bb[:, 2] >= X0) & (bb[:, 0] <= X1) & (bb[:, 3] >= Y0) & (bb[:, 1] <= Y1))
        key = "all" if sel.size == len(bb) else (sel.size, hash(sel.tobytes()))
        if key != self._base_key:
            self.base.set_verts(self._base_polys if key == "all" else [self._base_polys[i] for i in sel])
            self._base_key = key
        for t, x, y in self._labels:
            t.set_visible(X0 <= x <= X1 and Y0 <= y <= Y1)

    def _moving(self) -> list:
        arts = [self.cur_box, self.array_art, self.fibre_art] + list(self._live or [])
        return sorted(arts, key=lambda a: a.get_zorder())

    def _on_draw(self, _ev=None) -> None:
        """After every full draw: keep the view without the moving markers, then draw them on it."""
        try:
            self._bg = (self.canvas.copy_from_bbox(self.fig.bbox), tuple(self.fig.bbox.size))
            for a in self._moving():
                self.ax.draw_artist(a)
        except Exception:                             # noqa: BLE001
            self._bg = None

    def _blit(self) -> None:
        """Only the fibre / picked-device box / ruler being dragged changed: kept view + those, no full redraw."""
        if self._bg is None or self._bg[1] != tuple(self.fig.bbox.size):
            self._bg = None
            self.canvas.draw_idle()
            return
        try:
            self.canvas.restore_region(self._bg[0])
            for a in self._moving():
                self.ax.draw_artist(a)
            self.canvas.blit(self.fig.bbox)
        except Exception:                             # noqa: BLE001
            self._bg = None
            self.canvas.draw_idle()

    # ---------------------------------------------------------------- state --
    def _tick(self) -> None:
        """Follow the main window: where the fibre is and the picked device."""
        try:
            if not self.w.winfo_exists():
                return
        except tk.TclError:
            return
        try:
            st = self.state_fn() or {}
        except Exception:                             # noqa: BLE001 - the main window is closing
            st = {}
        key = (st.get("fibre"), st.get("current"))
        if key != self._state:
            self._state = key
            fib, cur = key
            if fib is not None:
                arr = [(fib[0] + (k - g.INPUT_FIBRE) * g.FIBRE_PITCH_UM, fib[1]) for k in range(1, g.N_FIBRES + 1)
                       if k != g.INPUT_FIBRE]
                self.array_art.set_offsets(np.array(arr))
                self.fibre_art.set_data([fib[0]], [fib[1]])
            else:
                self.array_art.set_offsets(np.empty((0, 2)))
                self.fibre_art.set_data([], [])
            if cur is not None and 0 <= cur < len(self.lay.devices):
                b, m = self.lay.devices[cur].bbox, 40.0
                self.cur_box.set_bounds(b[0] - m, b[1] - m, b[2] - b[0] + 2 * m, b[3] - b[1] + 2 * m)
                self.cur_box.set_visible(True)
            else:
                self.cur_box.set_visible(False)
            self._blit()
        self.w.after(600, self._tick)

    # ---------------------------------------------------------------- mouse --
    def _set_mode(self, m: str) -> None:
        self.mode.set(m)
        self._mode_changed()

    def _mode_changed(self) -> None:
        self._cancel_live()
        try:
            self.canvas.get_tk_widget().configure(cursor="crosshair" if self.mode.get() == "ruler" else "fleur")
        except (tk.TclError, AttributeError):
            pass

    def _px_um(self) -> float:
        return self._upp

    def snap_point(self, x: float, y: float) -> tuple:
        """(x, y, label): the nearest grating / device centre within SNAP_PX, else the point itself."""
        if self.snap.get() and len(self._snap_xy):
            d = np.hypot(self._snap_xy[:, 0] - x, self._snap_xy[:, 1] - y)
            i = int(np.argmin(d))
            if d[i] <= SNAP_PX * self._px_um():
                return self.snaps[i]
        return x, y, f"({x:,.1f}, {y:,.1f})"

    def device_at(self, x: float, y: float) -> Optional[int]:
        for i, d in enumerate(self.lay.devices):
            b = d.bbox
            if b[0] - 20 <= x <= b[2] + 20 and b[1] - 20 <= y <= b[3] + 20:
                return i
        return None

    def _scroll(self, ev) -> None:
        if ev.inaxes is not self.ax:
            return
        self.zoom(1 / 1.25 if ev.button == "up" else 1.25, ev.xdata, ev.ydata)

    def _press(self, ev) -> None:
        if ev.inaxes is not self.ax or ev.xdata is None:
            return
        try:
            self.canvas.get_tk_widget().focus_set()
        except tk.TclError:
            pass
        if ev.button in (2, 3) or (ev.button == 1 and self.mode.get() == "pan"):
            if ev.button == 1 and ev.dblclick:
                i = self.device_at(ev.xdata, ev.ydata)
                if i is not None and self.on_pick is not None:
                    self.on_pick(i)
                return
            self._drag = ("pan", ev.x, ev.y, self._c)
            return
        if ev.button == 1 and self.mode.get() == "ruler":
            p = self.snap_point(ev.xdata, ev.ydata)
            if self._pending is not None:                 # second click: finish
                self._finish_ruler(self._pending, p)
                return
            self._drag = ("ruler", p, ev.x, ev.y)
            self._show_live(p, p)

    def _motion(self, ev) -> None:
        if ev.inaxes is self.ax and ev.xdata is not None:
            i = self.device_at(ev.xdata, ev.ydata)
            txt = f"x {ev.xdata:10,.1f}   y {ev.ydata:10,.1f} µm"
            if i is not None:
                d = self.lay.devices[i]
                txt += f"    {d.name}: {d.kind_text()}, output {g.fibres_text(d.outputs)}"
            self.readout.set(txt)
        if self._drag is None and self._pending is None:
            return
        if self._drag is not None and self._drag[0] == "pan":
            _, px, py, (cx, cy) = self._drag
            self._set_view(cx - (ev.x - px) * self._upp, cy - (ev.y - py) * self._upp, self._upp)
            self._cull()
            self.canvas.draw_idle()
            return
        if ev.xdata is None:
            return
        start = self._pending if self._pending is not None else self._drag[1]
        self._show_live(start, self.snap_point(ev.xdata, ev.ydata))

    def _release(self, ev) -> None:
        drag, self._drag = self._drag, None
        if drag is None:
            return
        if drag[0] == "pan":
            self._after_view()
            return
        _, start, px, py = drag
        if ev.xdata is None:
            self._cancel_live()
            return
        if math.hypot(ev.x - px, ev.y - py) < 4:          # a click: wait for the end click
            self._pending = start
            return
        self._finish_ruler(start, self.snap_point(ev.xdata, ev.ydata))

    # --------------------------------------------------------------- rulers --
    def _ruler_artists(self, a, b, live: bool) -> list:
        ax = self.ax
        line, = ax.plot([a[0], b[0]], [a[1], b[1]], color=RULER, lw=1.8, marker="o", ms=4.5, mfc="white",
                        mec=RULER, zorder=11, alpha=0.8 if live else 1.0)
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        txt = ax.text((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, self._label(a, b), fontsize=8.5, color="white",
                      ha="center", va="center", zorder=12,
                      bbox=dict(boxstyle="round,pad=0.3", fc=RULER, ec="none", alpha=0.95))
        txt.set_visible(L > 0)
        if live:                                      # the ruler being dragged: drawn over the kept view
            line.set_animated(True)
            txt.set_animated(True)
        return [line, txt]

    @staticmethod
    def _label(a, b) -> str:
        dx, dy = b[0] - a[0], b[1] - a[1]
        return f"{fmt_um(math.hypot(dx, dy))}\ndx {dx:,.1f}  dy {dy:,.1f}"

    def _show_live(self, a, b) -> None:
        if self._live is None:
            self._live = self._ruler_artists(a, b, True)
        else:
            line, txt = self._live
            line.set_data([a[0], b[0]], [a[1], b[1]])
            txt.set_position(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2))
            txt.set_text(self._label(a, b))
            txt.set_visible(math.hypot(b[0] - a[0], b[1] - a[1]) > 0)
        self._blit()

    def _cancel_live(self) -> None:
        self._pending = None
        if self._live is not None:
            for a in self._live:
                a.remove()
            self._live = None
            self._blit()

    def _finish_ruler(self, a, b) -> None:
        self._cancel_live()
        if math.hypot(b[0] - a[0], b[1] - a[1]) <= 1e-9:
            return
        self.add_ruler(a, b)

    def add_ruler(self, a, b) -> dict:
        """a, b = (x, y, label). Returns the ruler (length, dx, dy in um)."""
        dx, dy = b[0] - a[0], b[1] - a[1]
        r = dict(a=a, b=b, length=math.hypot(dx, dy), dx=dx, dy=dy, art=self._ruler_artists(a, b, False))
        self.rulers.append(r)
        n = len(self.rulers)
        self.tree.insert("", "end", iid=str(id(r)), values=(n, f"{a[2]} → {b[2]}", fmt_um(r["length"]),
                                                             f"{dx:,.1f}", f"{dy:,.1f}"))
        self.tree.see(str(id(r)))
        self.canvas.draw_idle()
        return r

    def measure_devices(self) -> Optional[dict]:
        bn = self.lay.by_name()
        da, db = bn.get(self.dev_a.get()), bn.get(self.dev_b.get())
        if da is None or db is None or da is db:
            return None
        r = self.add_ruler((*da.ref, f"{da.name} input"), (*db.ref, f"{db.name} input"))
        self._show(r)
        return r

    def _selected(self) -> Optional[dict]:
        sel = self.tree.selection()
        return next((r for r in self.rulers if str(id(r)) == sel[0]), None) if sel else None

    def _highlight(self) -> None:
        cur = self._selected()
        for r in self.rulers:
            r["art"][0].set_linewidth(3.2 if r is cur else 1.8)
        self.canvas.draw_idle()

    def _show(self, r: dict) -> None:
        a, b = r["a"], r["b"]
        m = max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 0.25 + 150
        self.fit_box(min(a[0], b[0]) - m, max(a[0], b[0]) + m, min(a[1], b[1]) - m, max(a[1], b[1]) + m)

    def show_ruler(self) -> None:
        r = self._selected() or (self.rulers[-1] if self.rulers else None)
        if r is not None:
            self._show(r)

    def delete_ruler(self) -> None:
        r = self._selected() or (self.rulers[-1] if self.rulers else None)
        if r is None:
            return
        for a in r["art"]:
            a.remove()
        self.rulers.remove(r)
        self.tree.delete(str(id(r)))
        for k, iid in enumerate(self.tree.get_children(), 1):
            vals = list(self.tree.item(iid, "values"))
            vals[0] = k
            self.tree.item(iid, values=vals)
        self.canvas.draw_idle()

    def clear_rulers(self) -> None:
        self._cancel_live()
        while self.rulers:
            r = self.rulers.pop()
            for a in r["art"]:
                a.remove()
        self.tree.delete(*self.tree.get_children())
        self.canvas.draw_idle()
