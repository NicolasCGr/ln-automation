"""Scan viewer for ln_gui: a separate window to zoom into a laser scan and check that the dips on detector 1
(through port) and the peaks on detector 2 (drop port) line up.

- The whole scan or any part of it. Mouse wheel = zoom in / out around the cursor; the toolbar zooms to a box,
  pans, goes back / forward / home and saves a PNG. Zoomed out, each screen column shows the min and the max of
  the samples in it (at their own wavelengths, so narrow dips keep their depth and position); zoomed in far
  enough, every recorded sample is drawn.
- Cursor readout: the recorded sample nearest the cursor (wavelength, both detectors, row in the file). Raw
  values, nothing smoothed.
- "Find dips / peaks": dips on detector 1 and peaks on detector 2, matched by wavelength, with depth, width,
  peak height and the offset between them. Click a row to zoom to it; "Save list..." writes it as a CSV.

Nothing here changes the data or the saved scan file. Needs numpy + matplotlib only (no scipy).
"""
from __future__ import annotations

import csv
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from typing import Dict, List, Optional

import numpy as np

try:
    import matplotlib
    matplotlib.use("TkAgg")
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
    HAVE_MPL = True
except Exception:                                     # noqa: BLE001
    HAVE_MPL = False

COLORS = {1: "#1f6feb", 2: "#c0392b"}                # same as the Laser scan tab's plot: detector 1 blue, 2 red
RAW_FACTOR = 4                                      # draw every sample when fewer than 4 per screen column
SMOOTH_PM = 1.0                                     # dip / peak finder: running mean over 1 pm (positions, depths)
EXTREMUM_PM = 3.0                                   # finder: a dip / peak is the lowest / highest sample within +-3 pm
BASE_NM = 0.6                                       # finder: the level around a dip / peak is taken over 0.6 nm
MAX_FEATURES = 500                                  # finder: at most this many dips (the deepest) and peaks (the tallest)
SHALLOW = 0.15                                      # dips shallower than this: position less certain (greyed)
MAX_EXACT = 20000                                   # finder: candidates checked exactly (the deepest / tallest first)


# ------------------------------------------------------------------- data --
class ViewData:
    """One scan: wavelength (ascending) and the detector columns, every sample kept with its own wavelength."""

    def __init__(self, wl, cols, headers, name: str, source: str = ""):
        x = np.asarray(wl, dtype=np.float64)
        ys = [None if c is None else np.asarray(c, dtype=np.float32) for c in cols]
        self.order = None                                     # file row of each sample when re-sorted
        if x.size > 1 and not np.all(x[1:] >= x[:-1]):
            self.order = np.arange(x.size - 1, -1, -1) if np.all(x[1:] <= x[:-1]) else np.argsort(x, kind="stable")
            x = x[self.order]
            ys = [None if y is None else y[self.order] for y in ys]
        self.x = np.ascontiguousarray(x)
        self.y: Dict[int, Optional[np.ndarray]] = {k + 1: (None if y is None else np.ascontiguousarray(y))
                                                   for k, y in enumerate(ys[:2])}
        self.y.setdefault(2, None)
        h = list(headers or ())
        self.headers = [h[i] if len(h) > i and h[i] else d
                        for i, d in enumerate(("Wavelength (nm)", "Fine In 1 (V)", "Fine In 2 (V)"))]
        self.name = name
        self.source = source

    @property
    def n(self) -> int:
        return int(self.x.size)

    @property
    def detectors(self) -> List[int]:
        """The detectors this scan holds: [1, 2], or [1] / [2] for a file saved with one detector."""
        return [k for k in (1, 2) if self.y.get(k) is not None]

    def file_row(self, i: int) -> int:
        """1-based data row in the saved file (the row number Origin / Excel shows below the header)."""
        return int(self.order[i] if self.order is not None else i) + 1

    @classmethod
    def from_result(cls, res, name: str) -> "ViewData":
        return cls(res.wavelength_nm, [res.ch1_v, res.ch2_v], res.headers, name, "last scan (in memory)")

    @classmethod
    def from_file(cls, path) -> "ViewData":
        """A TOPAS 'Export data' scan file ("CTL Set Wavelength (nm)";"Fine In 1 (V)";"Fine In 2 (V)";)."""
        import ring_q as rq
        path = Path(path)
        with open(path, "r", encoding="utf-8-sig", errors="replace") as f:
            first = f.readline()
        headers = [h.strip().strip('"') for h in first.strip().split(";") if h.strip()]
        arr = rq.read_scan(path)
        if arr.ndim != 2 or arr.shape[1] < 2 or arr.shape[0] < 2:
            raise ValueError(f"{path.name}: expected a wavelength column and at least one detector column")
        cols = min(arr.shape[1], 3)
        good = np.all(np.isfinite(arr[:, :cols]), axis=1)
        arr = arr[good]
        # which column is which detector: by header ("Fine In 1" / "Fine In 2"; a file saved with one detector
        # has only that column), else by position (TOPAS: column 2 = Fine In 1, column 3 = Fine In 2)
        where = detector_columns(headers, cols)
        ys = [arr[:, where[k]] if where.get(k) is not None else None for k in (1, 2)]
        heads = [headers[0] if headers else "Wavelength (nm)"]
        for k in (1, 2):
            heads.append(headers[where[k]] if where.get(k) is not None and len(headers) > where[k]
                         else f"Fine In {k} (V)")
        return cls(arr[:, 0], ys, heads, path.stem, str(path))

    def label(self, k: int, names: Optional[dict] = None) -> str:
        port = self.headers[k].replace("(V)", "").strip()
        name = (names or {}).get(k, "").strip()
        return f"det. {k} ({port}{', ' + name if name else ''})"


def detector_columns(headers, ncols: int) -> Dict[int, Optional[int]]:
    """{detector: column index} of a scan file from its header names (Fine In 1 / Fine In 2); files whose
    headers name neither are read by position (column 1 = detector 1, column 2 = detector 2)."""
    h = [str(x).lower() for x in (headers or [])][:ncols]
    named = {k: next((i for i in range(1, len(h)) if f"fine in {k}" in h[i]), None) for k in (1, 2)}
    if named[1] is None and named[2] is None:
        return {1: 1 if ncols > 1 else None, 2: 2 if ncols > 2 else None}
    return named


# --------------------------------------------------------------- numerics --
def visible_range(x: np.ndarray, lo: float, hi: float):
    """Sample indices [i0, i1) covering lo..hi, plus one sample beyond each side (lines reach the edges)."""
    i0 = max(0, int(np.searchsorted(x, lo, "left")) - 1)
    i1 = min(x.size, int(np.searchsorted(x, hi, "right")) + 1)
    return i0, max(i0, i1)


def decimate(x: np.ndarray, y: np.ndarray, i0: int, i1: int, nbins: int):
    """Points to draw for samples i0..i1: every sample when there are few, else per bin its min and its max
    sample, in the order they were recorded and at their own wavelengths."""
    n = i1 - i0
    if n <= RAW_FACTOR * nbins:
        return x[i0:i1], y[i0:i1]
    per = n // nbins
    m = per * nbins
    yb = y[i0:i0 + m].reshape(nbins, per)
    a, b = yb.argmin(axis=1), yb.argmax(axis=1)
    base = i0 + np.arange(nbins) * per
    idx = np.empty(2 * nbins + (n - m), dtype=np.int64)
    idx[0:2 * nbins:2] = base + np.minimum(a, b)
    idx[1:2 * nbins:2] = base + np.maximum(a, b)
    idx[2 * nbins:] = np.arange(i0 + m, i1)
    return x[idx], y[idx]


def _smooth(y: np.ndarray, w: int) -> np.ndarray:
    """Running mean over w samples, centred (edges padded with the end values)."""
    y = np.asarray(y, dtype=np.float64)
    if w <= 1 or y.size == 0:
        return y.copy()
    h = w // 2
    p = np.concatenate((np.full(h, y[0]), y, np.full(w - 1 - h, y[-1])))
    c = np.concatenate(([0.0], np.cumsum(p)))
    return (c[w:] - c[:-w]) / w


def _rolling(y: np.ndarray, k: int, op) -> np.ndarray:
    """op (np.maximum or np.minimum) over k samples centred on each sample, in O(n) (van Herk / Gil-Werman)."""
    n = y.size
    if k <= 1 or n == 0:
        return y.copy()
    h = k // 2
    L = -(-(n + k - 1) // k) * k
    p = np.empty(L, dtype=y.dtype)
    p[:h], p[h:h + n], p[h + n:] = y[0], y, y[-1]
    blocks = p.reshape(-1, k)
    g = op.accumulate(blocks, axis=1).ravel()                       # from each block's start
    s = op.accumulate(blocks[:, ::-1], axis=1)[:, ::-1].ravel()     # to each block's end
    return op(s[:n], g[k - 1:k - 1 + n])


def _noise(raw: np.ndarray, w: int) -> float:
    """Sample-to-sample noise of raw (robust), as left after a w-sample running mean."""
    if raw.size < 3:
        return 0.0
    return 1.4826 * float(np.median(np.abs(np.diff(raw)))) / np.sqrt(2.0) / np.sqrt(max(w, 1))


def _prominence(s: np.ndarray, i: int, h: int, dip: bool):
    """(size, level, left shoulder, right shoulder) of the dip (peak) at sample i, looking at most h samples
    each way. On each side the shoulder is the highest (lowest) sample before the signal goes below (above)
    s[i] again; level = the lower (higher) shoulder value. Same idea as scipy.signal.peak_prominences with
    wlen = 2h + 1."""
    v = s[i]
    a = max(0, i - h)
    left, right = s[a:i], s[i + 1:min(s.size, i + h + 1)]
    beyond = (lambda seg: seg < v) if dip else (lambda seg: seg > v)
    pick = np.argmax if dip else np.argmin
    k = np.nonzero(beyond(left))[0]
    l0 = k[-1] + 1 if k.size else 0
    li = a + l0 + int(pick(left[l0:])) if l0 < left.size else i
    k = np.nonzero(beyond(right))[0]
    r1 = k[0] if k.size else right.size
    ri = i + 1 + int(pick(right[:r1])) if r1 > 0 else i
    if dip:
        level = min(s[li], s[ri])
        return level - v, level, li, ri
    level = max(s[li], s[ri])
    return v - level, level, li, ri


def _rank(size: np.ndarray, level: np.ndarray, dip: bool) -> np.ndarray:
    """Order of importance: dips by depth (size as a fraction of the level around them), so a dip where
    little light gets through counts as much as one of the same depth where a lot does; peaks by height."""
    if not dip:
        return size
    lev = np.asarray(level, dtype=np.float64)
    return np.where(lev > 0, size / np.where(lev > 0, lev, 1.0), 0.0)


def _extrema(x, s, kind: str, r: int, h: int, keep, lo_nm: float, hi_nm: float):
    """Dips (kind 'dip') or peaks ('peak') of the smoothed signal s. Returns (features, capped): capped is
    True when more were found than MAX_FEATURES and the shallowest dips / smallest peaks were left out.
    A candidate is the lowest (highest) sample within +-r samples. A quick pass drops the clearly small ones,
    then keep(i, size, level) decides on its exact prominence (_prominence). The deepest dips (as a fraction
    of the level, _rank) / tallest peaks come first; a weaker candidate inside an accepted one's half-height
    width is the same feature (noise along its bottom / top) and is dropped. Depth (dip, fraction) / height
    (peak, V), width and position are measured against a straight line between the feature's two shoulders."""
    n = s.size
    dip = kind == "dip"
    ext = _rolling(s, 2 * r + 1, np.minimum if dip else np.maximum)
    idx = np.nonzero(s == ext)[0]
    if idx.size == 0:
        return [], False
    side = _rolling(s, 2 * h + 1, np.maximum if dip else np.minimum)
    left, right = side[np.clip(idx - h, 0, n - 1)], side[np.clip(idx + h, 0, n - 1)]
    level = np.minimum(left, right) if dip else np.maximum(left, right)
    size = (level - s[idx]) if dip else (s[idx] - level)
    ok = keep(idx, size, level)                         # quick pass (this level can only be too generous)
    idx, size, level = idx[ok], size[ok], level[ok]
    if idx.size > MAX_EXACT:
        idx = idx[np.argsort(-_rank(size, level, dip), kind="stable")[:MAX_EXACT]]
    # exact prominence: on each side, look only as far as the first sample lower (dip) / higher (peak) than
    # this one, so a point on the slope between two resonances does not count as one
    ex = np.array([_prominence(s, int(i), h, dip) for i in idx.tolist()]).reshape(-1, 4)
    size, level = ex[:, 0], ex[:, 1]
    ok = keep(idx, size, level)
    idx, size, level, shoulders = idx[ok], size[ok], level[ok], ex[ok, 2:].astype(np.int64)
    claimed = np.zeros(n, dtype=bool)
    out = []
    order = np.argsort(-_rank(size, level, dip), kind="stable").tolist()
    for pos, j in enumerate(order):
        i = int(idx[j])
        if claimed[i]:
            continue
        if len(out) >= MAX_FEATURES:                        # full: was anything left out?
            rest = idx[order[pos:]]
            inside = (x[rest] >= lo_nm) & (x[rest] <= hi_nm) & ~claimed[rest]
            return sorted(out, key=lambda f: f["nm"]), bool(inside.any())
        # depth / height, width and position against a straight line between the two shoulders (the level
        # under the dip / peak, also where it slopes)
        li, ri = int(shoulders[j, 0]), int(shoulders[j, 1])
        seg = s[li:ri + 1]
        if ri > li and x[ri] > x[li]:
            line = s[li] + (s[ri] - s[li]) * (x[li:ri + 1] - x[li]) / (x[ri] - x[li])
        else:
            line = np.full(seg.size, s[i])
        c = i - li
        lev = float(line[c])
        if dip:
            if lev <= 0:
                continue
            rel = seg / line
            amount = 1.0 - float(rel[c])
            inside = rel < 1.0 - 0.5 * amount
        else:
            rel = seg - line
            amount = float(rel[c])
            inside = rel > 0.5 * amount
        lo_out, hi_out = np.nonzero(~inside[:c])[0], np.nonzero(~inside[c:])[0]
        a = li + (lo_out[-1] + 1 if lo_out.size else 0)
        b = li + c + (hi_out[0] - 1 if hi_out.size else inside.size - 1 - c)
        claimed[a:b + 1] = True
        if not lo_nm <= x[i] <= hi_nm:
            continue
        # position = middle of the half-height width: steadier than the lowest / highest sample on a broad,
        # noisy bottom, and less pulled sideways when the level around the dip slopes
        centre = 0.5 * (x[a] + x[b]) if b > a else x[i]
        f = dict(nm=float(centre), extreme_nm=float(x[i]), value=float(s[i]), level=lev,
                 fwhm_nm=float(x[b] - x[a]) if b > a else 0.0)
        f["depth" if dip else "height_v"] = amount
        out.append(f)
    return sorted(out, key=lambda f: f["nm"]), False


def find_resonances(data: ViewData, lo_nm: float, hi_nm: float, min_depth: float = 0.05):
    """Dips on detector 1 at least min_depth deep (fraction of the level around them) and peaks on detector 2
    clearly above its noise, between lo_nm and hi_nm, matched by wavelength.
    Returns (rows, summary text). Row keys: dip / peak (feature dicts or None), dlam_pm (peak - dip)."""
    x = data.x
    a = max(0, int(np.searchsorted(x, lo_nm - BASE_NM, "left")))
    b = min(x.size, int(np.searchsorted(x, hi_nm + BASE_NM, "right")))
    if b - a < 50:
        return [], "Too few samples here to look for dips and peaks."
    xs = x[a:b]
    dx = (xs[-1] - xs[0]) / (xs.size - 1)
    if dx <= 0:
        return [], "The wavelength does not change over this range."
    w = max(1, int(round(SMOOTH_PM * 1e-3 / dx)))           # running mean over 1 pm
    r = max(1, int(round(EXTREMUM_PM * 1e-3 / dx)))         # a dip / peak = lowest / highest within +-3 pm
    h = max(2, int(round(BASE_NM / dx)))                    # its level: within 0.6 nm on each side
    dips, peaks, notes = [], [], []
    if data.y[1] is not None:
        raw1 = np.asarray(data.y[1][a:b], dtype=np.float64)
        s1 = _smooth(raw1, w)
        n1 = 6.0 * _noise(raw1, w)
        dips, capped = _extrema(xs, s1, "dip", r, h,
                                lambda i, size, lev: (lev > 0) & (size >= min_depth * lev) & (size >= n1), lo_nm, hi_nm)
        notes.append(f"{len(dips)} dip{'s' * (len(dips) != 1)} on detector 1 (at least {min_depth:.0%} deep"
                     + (f"; more than {MAX_FEATURES}, so only the {MAX_FEATURES} deepest are listed: zoom in and use "
                        f"Find in view for the rest" if capped else "") + ")")
    if data.y[2] is not None:
        raw2 = np.asarray(data.y[2][a:b], dtype=np.float64)
        s2 = _smooth(raw2, w)
        n2 = 6.0 * _noise(raw2, w)
        thr = [max(n2, 1e-4)]

        def keep_peak(i, size, lev):
            thr[0] = max(n2, 0.01 * float(size.max()) if size.size else 0.0, 1e-4)
            return size >= thr[0]
        peaks, capped = _extrema(xs, s2, "peak", r, h, keep_peak, lo_nm, hi_nm)
        notes.append(f"{len(peaks)} peak{'s' * (len(peaks) != 1)} on detector 2 (at least {thr[0] * 1000:.2g} mV"
                     + (f"; more than {MAX_FEATURES}, so only the {MAX_FEATURES} tallest are listed: zoom in and "
                        f"use Find in view for the rest" if capped else "") + ")")
    # match: closest pairs first, within half the sum of the two widths (at least 5 pm)
    cands = sorted((abs(p["nm"] - d["nm"]), i, j) for i, d in enumerate(dips) for j, p in enumerate(peaks)
                   if abs(p["nm"] - d["nm"]) <= max(0.5 * (d["fwhm_nm"] + p["fwhm_nm"]), 0.005))
    pair_of_dip, used = {}, set()
    for _dist, i, j in cands:
        if i not in pair_of_dip and j not in used:
            pair_of_dip[i] = j
            used.add(j)
    rows = []
    for i, d in enumerate(dips):
        p = peaks[pair_of_dip[i]] if i in pair_of_dip else None
        rows.append(dict(dip=d, peak=p, dlam_pm=(p["nm"] - d["nm"]) * 1000 if p else None))
    rows += [dict(dip=None, peak=p, dlam_pm=None) for j, p in enumerate(peaks) if j not in used]
    rows.sort(key=lambda r: (r["dip"] or r["peak"])["nm"])
    for r in rows:
        r["shallow"] = r["dip"] is not None and r["dip"]["depth"] < SHALLOW
    pairs = [r for r in rows if r["dlam_pm"] is not None]
    firm = [r["dlam_pm"] for r in pairs if not r["shallow"]]
    offs = firm or [r["dlam_pm"] for r in pairs]
    if offs:
        which = (f"the {len(firm)} dip{'s' * (len(firm) != 1)} at least {SHALLOW:.0%} deep" if firm
                 else f"{len(offs)} shallow dip{'s' * (len(offs) != 1)} only, so less certain")
        notes.append(f"{len(pairs)} matched; drop peak - through dip: median {np.median(offs):+.1f} pm over {which} "
                     f"(range {min(offs):+.1f} to {max(offs):+.1f} pm)")
    elif dips and peaks:
        notes.append("none of them line up")
    return rows, "; ".join(notes) + "."


def save_rows_csv(path, rows: List[dict], data: ViewData, summary: str) -> None:
    with open(path, "w", newline="", encoding="utf-8") as f:
        wr = csv.writer(f)
        wr.writerow([f"# {data.name}: {summary}"])
        wr.writerow(["#", "dip wavelength (nm)", "dip depth (%)", "dip width FWHM (pm)", "dip level around it (V)",
                     "dip bottom (V)", "drop peak wavelength (nm)", "drop peak height (mV)",
                     "drop peak width FWHM (pm)", "peak - dip (pm)", "note"])
        for n, r in enumerate(rows, start=1):
            d, p = r["dip"], r["peak"]
            wr.writerow([n,
                         f"{d['nm']:.5f}" if d else "", f"{100 * d['depth']:.1f}" if d else "",
                         f"{1000 * d['fwhm_nm']:.1f}" if d else "", f"{d['level']:.5g}" if d else "",
                         f"{d['value']:.5g}" if d else "",
                         f"{p['nm']:.5f}" if p else "", f"{1000 * p['height_v']:.3f}" if p else "",
                         f"{1000 * p['fwhm_nm']:.1f}" if p else "",
                         f"{r['dlam_pm']:+.1f}" if r["dlam_pm"] is not None else "",
                         f"shallow dip (under {SHALLOW:.0%}): position less certain" if r.get("shallow") else ""])


# ----------------------------------------------------------------- window --
class ScanViewer(tk.Toplevel):
    """The viewer window. names: {1: "through", 2: "drop"} from the Laser scan tab."""

    def __init__(self, master, data: ViewData, names: Optional[dict] = None):
        if not data.detectors:
            raise ValueError(f"{data.name} has no detector column to show")
        super().__init__(master)
        self.d = data
        self.names = dict(names or {})
        self.rows: List[dict] = []
        self.summary = ""
        self.axes: Dict[int, object] = {}
        self.lines: Dict[int, object] = {}
        self.cursor_lines: list = []
        self.marks: list = []
        self._pending = False
        self.title(f"Scan viewer - {data.name}")
        self.geometry("1440x830")
        self.minsize(980, 560)

        top = ttk.Frame(self, padding=(10, 8, 10, 2))
        top.pack(side="top", fill="x")
        x0, x1 = (float(data.x[0]), float(data.x[-1])) if data.n else (0.0, 1.0)
        ttk.Label(top, text=data.name, font=("TkDefaultFont", 11, "bold")).pack(side="left")
        only = ("" if len(data.detectors) == 2 else
                f",  detector {data.detectors[0]} only (detector {3 - data.detectors[0]} was not saved)")
        ttk.Label(top, text=f"   {data.n:,} samples, {x0:.3f} - {x1:.3f} nm{only}   ({data.source})",
                  style="Hint.TLabel").pack(side="left")
        self.mode = tk.StringVar(value="stacked" if len(data.detectors) == 2 else "overlay")
        self.auto_y = tk.BooleanVar(value=True)
        ttk.Button(top, text="Whole scan", command=self.show_all).pack(side="right")
        ttk.Button(top, text="Fit Y to view", command=lambda: (self.fit_y(), self.canvas.draw_idle())).pack(
            side="right", padx=6)
        ttk.Checkbutton(top, text="Fit Y when wheel-zooming", variable=self.auto_y).pack(side="right", padx=6)
        if len(data.detectors) == 2:
            for val, txt in (("overlay", "One plot"), ("stacked", "Stacked")):
                ttk.Radiobutton(top, text=txt, value=val, variable=self.mode,
                                command=self._rebuild).pack(side="right", padx=4)

        pane = ttk.PanedWindow(self, orient="horizontal")
        pane.pack(side="top", fill="both", expand=True, padx=8, pady=4)
        left = ttk.Frame(pane)
        right = ttk.Frame(pane, padding=(8, 0, 0, 0))
        pane.add(left, weight=1)
        pane.add(right, weight=0)

        self.readout = tk.StringVar(value="Move the mouse over the plot to read the samples under the cursor.")
        ttk.Label(left, textvariable=self.readout, font=("Consolas", 10)).pack(side="bottom", fill="x", pady=(2, 0))
        ttk.Label(left, text="Mouse wheel: zoom around the cursor.  Toolbar: magnifier = box zoom, cross = pan, "
                             "arrows = back / forward, house = whole scan, disk = save PNG.",
                  style="Hint.TLabel").pack(side="bottom", fill="x")
        self.view_info = tk.StringVar(value="")
        ttk.Label(left, textvariable=self.view_info, style="Hint.TLabel").pack(side="bottom", fill="x")
        plotf = ttk.Frame(left)
        plotf.pack(side="top", fill="both", expand=True)
        self.fig = Figure(figsize=(9.5, 6.4), dpi=100)
        self.canvas = FigureCanvasTkAgg(self.fig, master=plotf)
        self.toolbar = NavigationToolbar2Tk(self.canvas, plotf)     # packs itself at the bottom of plotf
        self.toolbar.update()
        self.canvas.get_tk_widget().pack(side="top", fill="both", expand=True)
        self.canvas.mpl_connect("scroll_event", self._on_scroll)
        self.canvas.mpl_connect("motion_notify_event", self._on_move)
        self.canvas.mpl_connect("axes_leave_event", lambda _e: self._hide_cursor())
        self.canvas.mpl_connect("resize_event", lambda _e: self._on_xlim(None))    # redraw at the new width

        self._build_finder(right)
        self._rebuild(initial=True)
        self.bind("<Escape>", lambda _e: self.destroy())

    # ---- finder panel
    def _build_finder(self, right) -> None:
        title = {(1, 2): "Dips (detector 1) and peaks (detector 2)",
                 (1,): "Dips (detector 1; detector 2 not in this scan)",
                 (2,): "Peaks (detector 2; detector 1 not in this scan)"}[tuple(self.d.detectors)]
        box = ttk.LabelFrame(right, text=title, padding=(8, 6))
        box.pack(fill="both", expand=True)
        r0 = ttk.Frame(box)
        r0.pack(fill="x")
        ttk.Label(r0, text="Dips at least").pack(side="left")
        self.min_depth = tk.StringVar(value="5")
        ttk.Entry(r0, textvariable=self.min_depth, width=4, justify="right").pack(side="left", padx=3)
        ttk.Label(r0, text="% deep").pack(side="left")
        r1 = ttk.Frame(box)
        r1.pack(fill="x", pady=(6, 0))
        ttk.Button(r1, text="Find in view", command=lambda: self.find(whole=False)).pack(side="left")
        ttk.Button(r1, text="Find in whole scan", command=lambda: self.find(whole=True)).pack(side="left", padx=6)
        self.btn_save_list = ttk.Button(r1, text="Save list...", command=self.save_list, state="disabled")
        self.btn_save_list.pack(side="left")
        self.find_info = tk.StringVar(value="")
        ttk.Label(box, textvariable=self.find_info, wraplength=500, justify="left").pack(fill="x", pady=(6, 4))
        cols = (("n", "#", 30), ("dip", "dip (nm)", 78), ("depth", "depth", 48), ("width", "width (pm)", 74),
                ("peak", "drop peak (nm)", 108), ("height", "peak (mV)", 72), ("off", "offset (pm)", 78))
        tf = ttk.Frame(box)
        tf.pack(fill="both", expand=True)
        self.tree = ttk.Treeview(tf, columns=[c[0] for c in cols], show="headings", selectmode="browse")
        for key, text, w in cols:
            self.tree.heading(key, text=text, anchor="e" if key != "n" else "w")
            self.tree.column(key, width=w, minwidth=28, anchor="e" if key != "n" else "w", stretch=key == "off")
        sb = ttk.Scrollbar(tf, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=sb.set)
        self.tree.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        self.tree.bind("<<TreeviewSelect>>", self._on_select)
        self.tree.tag_configure("shallow", foreground="#8a8a8a")
        ttk.Label(box, text="Click a row to zoom to it. Depth = how far detector 1 drops below the level around "
                            "the dip; width = full width at half depth. Offset = drop peak wavelength minus "
                            "through dip wavelength: 0 means they line up; the same small offset on every row "
                            "means one detector answers a little later than the other (slower detector or "
                            "lower bandwidth setting). Grey rows: dips under 15 % deep, whose position fringes in "
                            "detector 1 can move by several pm (the drop peak's position is the steadier one). "
                            "Found on lightly smoothed data (1 pm); the plot and the cursor readout show the raw "
                            "samples.",
                  style="Hint.TLabel", wraplength=500, justify="left").pack(fill="x", pady=(6, 0))

    # ---- axes
    def _rebuild(self, initial: bool = False) -> None:
        old = None if initial or not self.axes else self.main.get_xlim()
        self.fig.clear()
        self.axes, self.lines, self.cursor_lines, self.marks = {}, {}, [], []
        dets = self.d.detectors                             # [1, 2], or one detector if the file has one
        two = len(dets) == 2
        if two and self.mode.get() == "stacked":
            ax1 = self.fig.add_subplot(211)
            ax2 = self.fig.add_subplot(212, sharex=ax1)
            ax1.tick_params(labelbottom=False)
            self.fig.subplots_adjust(left=0.085, right=0.975, top=0.955, bottom=0.085, hspace=0.06)
            self.axes = {1: ax1, 2: ax2}
            self.cursor_lines = [ax.axvline(0, color="0.35", lw=0.7, ls="--", visible=False) for ax in (ax1, ax2)]
        else:
            ax1 = self.fig.add_subplot(111)
            self.axes = {dets[0]: ax1}
            if two:
                self.axes[2] = ax1.twinx()
            self.fig.subplots_adjust(left=0.085, right=0.915 if two else 0.975, top=0.955, bottom=0.085)
            self.cursor_lines = [ax1.axvline(0, color="0.35", lw=0.7, ls="--", visible=False)]
        self.main = ax1                                     # the x range (zoom, pan, finder) is read from it
        for k, ax in self.axes.items():
            (self.lines[k],) = ax.plot([], [], color=COLORS[k], lw=0.8)
            ax.set_ylabel(self.d.label(k, self.names) + "  (V)", color=COLORS[k])
            ax.tick_params(axis="y", colors=COLORS[k])
            ax.grid(True, alpha=0.3)
            ax.callbacks.connect("xlim_changed", self._on_xlim)
        (self.axes[max(self.axes)] if two and self.mode.get() == "stacked" else ax1).set_xlabel(self.d.headers[0])
        ax1.set_title(self.d.name, fontsize=10)
        if self.d.n:
            full = (float(self.d.x[0]), float(self.d.x[-1]) + (1e-6 if self.d.n == 1 else 0.0))
            ax1.set_xlim(*full)
            self._refresh()
            self.fit_y()
            self.toolbar.update()                    # forget the old axes' zoom history
            self.toolbar.push_current()              # "home" = the whole scan
            if old is not None:
                ax1.set_xlim(*old)
                self._refresh()
                self.fit_y()
                self.toolbar.push_current()
        for ax in self.axes.values():
            ax.set_autoscale_on(False)
        self._draw_marks()
        self.canvas.draw_idle()

    def _visible(self):
        lo, hi = self.main.get_xlim()
        return visible_range(self.d.x, min(lo, hi), max(lo, hi))

    def _on_xlim(self, _ax) -> None:
        if not self._pending:
            self._pending = True
            self.after_idle(self._refresh)

    def _refresh(self) -> None:
        self._pending = False
        if not self.axes or not self.winfo_exists():
            return
        i0, i1 = self._visible()
        nb = max(400, self.canvas.get_tk_widget().winfo_width())
        raw = True
        for k, line in self.lines.items():
            y = self.d.y[k]
            xs, ys = decimate(self.d.x, y, i0, i1, nb)
            raw = raw and xs.size == i1 - i0
            line.set_data(xs, ys)
        lo, hi = self.main.get_xlim()
        n_vis = max(0, i1 - i0 - 2)
        self.view_info.set(f"View: {min(lo, hi):.4f} - {max(lo, hi):.4f} nm ({abs(hi - lo) * 1000:,.1f} pm wide), "
                           f"{n_vis:,} samples: " + ("every sample drawn." if raw else
                           f"min and max of each of {nb:,} screen columns drawn (zoom in to see every sample)."))
        self.canvas.draw_idle()

    def fit_y(self) -> None:
        i0, i1 = self._visible()
        for k, ax in self.axes.items():
            y = self.d.y.get(k)
            seg = y[i0:i1] if y is not None else np.empty(0)
            if seg.size == 0:
                continue
            lo, hi = float(seg.min()), float(seg.max())
            pad = 0.06 * (hi - lo) if hi > lo else max(abs(hi) * 0.05, 1e-4)
            ax.set_ylim(lo - pad, hi + pad)

    def show_all(self) -> None:
        if not self.d.n:
            return
        self.toolbar.push_current()
        self.main.set_xlim(float(self.d.x[0]), float(self.d.x[-1]))
        self.fit_y()
        self.toolbar.push_current()
        self.canvas.draw_idle()

    def zoom_to(self, lo: float, hi: float, fit: bool = True) -> None:
        self.toolbar.push_current()
        self.main.set_xlim(lo, hi)
        if fit:
            self.fit_y()
        self.toolbar.push_current()
        self.canvas.draw_idle()

    def _on_scroll(self, ev) -> None:
        if ev.inaxes is None or ev.xdata is None or not self.d.n:
            return
        f = 0.75 if ev.button == "up" else 1 / 0.75
        lo, hi = self.main.get_xlim()
        c = float(ev.xdata)
        new_lo, new_hi = c - (c - lo) * f, c + (hi - c) * f
        full_lo, full_hi = float(self.d.x[0]), float(self.d.x[-1])
        dx = (full_hi - full_lo) / max(self.d.n - 1, 1)
        if new_hi - new_lo >= (full_hi - full_lo) * 1.02:
            new_lo, new_hi = full_lo, full_hi
        if new_hi - new_lo < 20 * dx:                       # no closer than ~20 samples across the plot
            return
        self.zoom_to(new_lo, new_hi, fit=self.auto_y.get())

    # ---- cursor readout
    def _hide_cursor(self) -> None:
        for ln in self.cursor_lines:
            ln.set_visible(False)
        self.canvas.draw_idle()

    def _on_move(self, ev) -> None:
        if ev.inaxes is None or ev.xdata is None or not self.d.n:
            return
        x = self.d.x
        i = int(np.searchsorted(x, ev.xdata))
        if i >= x.size or (i > 0 and abs(x[i - 1] - ev.xdata) <= abs(x[i] - ev.xdata)):
            i -= 1
        i = max(0, min(i, x.size - 1))
        for ln in self.cursor_lines:
            ln.set_xdata([x[i], x[i]])
            ln.set_visible(True)
        parts = [f"{x[i]:.5f} nm"] + [f"{self.d.label(k, self.names)} {self.d.y[k][i]:.5g} V"
                                      for k in (1, 2) if self.d.y[k] is not None]
        self.readout.set("   ".join(parts) + f"   (file row {self.d.file_row(i):,})")
        self.canvas.draw_idle()

    # ---- dips / peaks
    def find(self, whole: bool) -> None:
        try:
            md = float(self.min_depth.get()) / 100.0
            if not 0.005 <= md <= 0.95:
                raise ValueError
        except ValueError:
            messagebox.showerror("Scan viewer", "Dip depth: enter a number between 0.5 and 95 (%).", parent=self)
            return
        if whole:
            lo, hi = float(self.d.x[0]), float(self.d.x[-1])
        else:
            lo, hi = sorted(self.main.get_xlim())
        self.configure(cursor="watch")
        self.update_idletasks()
        try:
            self.rows, self.summary = find_resonances(self.d, lo, hi, md)
        finally:
            self.configure(cursor="")
        where = "whole scan" if whole else f"{lo:.3f} - {hi:.3f} nm"
        self.find_info.set(f"{where}: {self.summary}")
        self.tree.delete(*self.tree.get_children())
        for n, r in enumerate(self.rows, start=1):
            d, p = r["dip"], r["peak"]
            self.tree.insert("", "end", iid=str(n - 1), values=(
                n, f"{d['nm']:.4f}" if d else "-", f"{d['depth']:.0%}" if d else "-",
                f"{d['fwhm_nm'] * 1000:.0f}" if d else "-", f"{p['nm']:.4f}" if p else "-",
                f"{p['height_v'] * 1000:.2f}" if p else "-",
                f"{r['dlam_pm']:+.1f}" if r["dlam_pm"] is not None else "-"),
                tags=("shallow",) if r.get("shallow") else ())
        self.btn_save_list.configure(state="normal" if self.rows else "disabled")
        self._draw_marks()
        self.canvas.draw_idle()

    def _draw_marks(self) -> None:
        for a in self.marks:
            try:
                a.remove()
            except Exception:                         # noqa: BLE001
                pass
        self.marks = []
        for n, r in enumerate(self.rows, start=1):
            for key, k, sym, dy in (("dip", 1, "v", -4), ("peak", 2, "^", 4)):
                f = r[key]
                if f is None or k not in self.axes:
                    continue
                ax = self.axes[k]
                y = f["value"]
                self.marks += ax.plot([f["nm"]], [y], sym, ms=6, mfc="none", mec="black", mew=0.9)
                self.marks.append(ax.annotate(str(n), (f["nm"], y), textcoords="offset points", xytext=(6, dy),
                                              ha="left", va="center", fontsize=8, color="black",
                                              annotation_clip=True))

    def _on_select(self, _e=None) -> None:
        sel = self.tree.selection()
        if not sel:
            return
        r = self.rows[int(sel[0])]
        feats = [f for f in (r["dip"], r["peak"]) if f]
        c = feats[0]["nm"]
        half = max(4 * max(f["fwhm_nm"] for f in feats), 0.02)
        self.zoom_to(c - half, c + half)

    def save_list(self) -> None:
        if not self.rows:
            return
        start = Path(self.d.source).parent if self.d.source and Path(self.d.source).exists() else Path.cwd()
        path = filedialog.asksaveasfilename(parent=self, title="Save the dip / peak list",
                                            initialdir=str(start), initialfile=f"{self.d.name}_dips_peaks.csv",
                                            defaultextension=".csv", filetypes=[("CSV", "*.csv")])
        if not path:
            return
        try:
            save_rows_csv(path, self.rows, self.d, self.summary)
        except OSError as e:
            messagebox.showerror("Scan viewer", f"Could not save the list:\n{e}", parent=self)