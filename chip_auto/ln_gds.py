"""
Chip layouts (GDS files) for the Chip tab: find the devices, name them, map them onto the stage.

Reading a GDS (needs gdstk:  py -3.12 -m pip install gdstk):
  * the top cell is flattened (KLayout's $$$CONTEXT_INFO$$$ cell is skipped); one layer is used, by default
    the one with the most shapes (layer 2/0 on SLS_101026_Sample2, 1/0 on ErLNSuperRadiance_SlowLight)
  * shapes whose outlines overlap or touch (within TOUCH_UM) are one DEVICE: its gratings, waveguides and
    rings. Groups shorter than MIN_DEVICE_HEIGHT_UM or with fewer than 2 gratings are ignored (text labels).
  * GRATINGS: all gratings point the same way (-y), so the lowest points of a device are the far ends of its
    gratings. Low points closer than GRATING_MERGE_UM are one grating; its middle is used.
  * devices whose gratings are on the same line (within LINE_TOL_UM) form a ROW, numbered from the bottom of
    the layout; in a row devices are numbered from the left (column 0, 1, ...)
  * NAMES: one name per row: "C" -> C0, C1, ...; "F/H" alternates F0, H0, F1, H1, ... Known layouts are
    recognised by their row spacing and named automatically (KNOWN_LAYOUTS).

Fibre array (4 fibres 250 um apart, numbered 1-4 from the left; fibre 2 is the INPUT):
  * a device's REFERENCE point is its INPUT grating, where fibre 2 goes: the 2nd grating from the left on
    devices with 4 gratings, the left grating on devices with 2. Stage positions, calibration and Go to all
    refer to it (the fibre position shown is fibre 2's).
  * rings are counted from the layout (closed loops of waveguide large enough to be a ring, see count_rings)
  * OUTPUT fibres: 2 gratings -> the right grating = fibre 3. 4 gratings: odd number of rings -> fibres 1 and 3,
    even -> fibres 3 and 4 (tracing the light through the chain of rings). Going from odd- to even-ring devices
    (or back) means moving the output cables; a run groups the devices so that happens once and pauses for it.

Calibration (stage position = rotation + uniform scale + shift of the layout position, maybe mirrored):
  * from 2 or more devices whose stage position is known (fibre aligned and optimized on each)
  * "mirrored" means the stage's X or Y runs the other way from the layout's. 2 devices (or any number on one
    line) cannot tell; 3 devices not on one line can, and the answer stays true for the setup (it only depends
    on how the motors are mounted), so later chips can be calibrated with 2 devices.
  * with 3+ devices the residuals show whether every point was taken on the device it was named as.

Height (optional): a fibre-height reading at 3+ calibration devices not on one line gives the chip's tilt
(a plane through the readings).

Safety: automatic moves stay inside an Area (layout coordinates) around the devices of a run plus a margin.
A move goes X first or Y first, whichever keeps the corner of its L-shaped path inside the area; if neither
does (a chip turned a lot relative to the stage), it is split into a staircase of shorter X / Y steps.
"""
from __future__ import annotations

import collections
import json
import math
import re
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

try:
    import gdstk
except ImportError:                               # the rest of the GUI works without it
    gdstk = None

INSTALL_HINT = "py -3.12 -m pip install gdstk"

TOUCH_UM = 1.0                # shapes this close are one device
MIN_DEVICE_HEIGHT_UM = 100.0  # shorter groups are labels / marks
LOW_BAND_UM = 3.0             # how far above a device's lowest point still counts as a grating end
GRATING_MERGE_UM = 60.0       # low points closer than this are one grating (gratings are 127 / 250 um apart)
LINE_TOL_UM = 2.0             # gratings within this of each other in y are on one row line
DRAW_MAX_POINTS = 160         # points per shape kept for drawing the map

# fibre array
FIBRE_PITCH_UM = 250.0        # distance between neighbouring fibres (= the gratings' pitch)
N_FIBRES = 4                  # fibres 1-4, left to right on the layout
INPUT_FIBRE = 2               # the input fibre
REF_VERSION = "input-grating" # what a device's reference point is (profiles from before are not restored)
# ring counting (count_rings): enclosed holes at least this big are rings (letters' holes are ~1000 um2)
RING_RES_UM = 1.0
RING_MIN_AREA_UM2 = 3000.0
RING_MIN_SIZE_UM = 40.0

XY = Tuple[float, float]

# layouts recognised by their row lines: offsets of each grating line from the lowest one (um), devices per
# line, and the row names (from the bottom). Offsets match within 5 um.
KNOWN_LAYOUTS = (
    dict(name="SLS_101026_Sample2", offsets=(0, 800, 1300, 1595, 2045, 2590, 3955),
         counts=(6, 6, 6, 6, 11, 6, 6), rows=("C", "B", "A", "G", "F/H", "D", "E")),
    dict(name="ErLNSuperRadiance_SlowLight", offsets=(0, 300, 800, 1600, 2975, 3425, 4045),
         counts=(6, 6, 6, 6, 6, 11, 6), rows=("A", "B", "C", "D", "G", "F/H", "E")),
)

ROW_NAME_RE = re.compile(r"^[A-Za-z0-9_\-]+(/[A-Za-z0-9_\-]+)*$")


class LayoutError(Exception):
    """The GDS could not be read or has no devices."""


class CalibrationError(Exception):
    """The calibration points cannot give a stage mapping."""


class UnsafeMove(Exception):
    """A move would leave the allowed area."""


# ----------------------------------------------------------------- layout --
@dataclass
class Device:
    line: int                                  # row line index (0 = lowest in the layout)
    col: int                                   # position along the line (0 = leftmost)
    tips: List[XY]                             # grating ends, left to right (layout um)
    bbox: Tuple[float, float, float, float]    # x0, y0, x1, y1
    name: str = ""
    rings: Optional[int] = None                # rings found in the layout (4-grating devices; None = not counted)

    @property
    def input_index(self) -> int:
        """Index into tips of the input grating: the left one of 2 gratings, else the 2nd from the left."""
        return 0 if len(self.tips) <= 2 else 1

    @property
    def input_grating(self) -> int:
        return self.input_index + 1

    @property
    def ref(self) -> XY:
        """The device's reference point: its input grating, where fibre 2 (the input fibre) goes."""
        return self.tips[self.input_index]

    @property
    def center(self) -> XY:
        return (self.bbox[0] + self.bbox[2]) / 2, (self.bbox[1] + self.bbox[3]) / 2

    def fibre_xy(self, k: int) -> XY:
        """Where fibre k (1-4) sits on the layout when fibre 2 is on the input grating."""
        return self.ref[0] + (k - INPUT_FIBRE) * FIBRE_PITCH_UM, self.ref[1]

    @property
    def outputs(self) -> Optional[Tuple[int, ...]]:
        """Output fibres: (3,) for 2 gratings; (1, 3) odd rings / (3, 4) even rings for 4 gratings; None when
        the rule does not apply (other grating counts, rings not found)."""
        if len(self.tips) == 2:
            return (3,)
        if len(self.tips) == 4 and self.rings:
            return (1, 3) if self.rings % 2 else (3, 4)
        return None

    @property
    def parity(self) -> str:
        return "" if not self.rings else ("odd" if self.rings % 2 else "even")

    def kind_text(self) -> str:
        """e.g. '4 gratings, 3 rings (odd)' or '2 gratings (spiral)'."""
        if len(self.tips) == 2:
            return "2 gratings"
        if self.rings:
            return f"{len(self.tips)} gratings, {self.rings} ring{'s' if self.rings != 1 else ''} ({self.parity})"
        return f"{len(self.tips)} gratings" + (", rings not found" if len(self.tips) == 4 else "")


def fibres_text(fibres: Optional[Sequence[int]]) -> str:
    """(1, 3) -> 'fibres 1 + 3'; (3,) -> 'fibre 3'; None -> 'unknown'."""
    if not fibres:
        return "unknown"
    return ("fibre " if len(fibres) == 1 else "fibres ") + " + ".join(str(k) for k in fibres)


def array_span() -> Tuple[float, float]:
    """How far the fibre array reaches left / right of the input fibre along the layout's x (um)."""
    return -(INPUT_FIBRE - 1) * FIBRE_PITCH_UM, (N_FIBRES - INPUT_FIBRE) * FIBRE_PITCH_UM


# ---------------------------------------------------------- output cabling --
def compatible(dev_out: Optional[Sequence[int]], cabling: Optional[Sequence[int]]) -> bool:
    """Can a device with these output fibres be measured with the output cables on `cabling`?"""
    if dev_out is None or cabling is None:
        return True
    return set(dev_out) <= set(cabling)


def cabling_plan(devices: Sequence[Device], snake: bool = True,
                 group: bool = True) -> Tuple[List[Device], List[Optional[Tuple[int, ...]]]]:
    """Run order and the output cabling needed at each device. The order is row by row (run_order); with
    `group`, the devices the first cabling serves come first, then the others (each group in row order), so
    the cables are moved once. 2-grating devices (fibre 3, served by both cablings) go with the first group.
    Returns (devices in run order, cabling at each)."""
    order = run_order(devices, snake)
    needs = [d.outputs for d in order if d.outputs is not None and len(d.outputs) > 1]
    first = needs[0] if needs else None
    devs = order
    if group and first is not None:
        devs = run_order([d for d in order if compatible(d.outputs, first)], snake) + \
               run_order([d for d in order if not compatible(d.outputs, first)], snake)
    cab, out = first, []
    for d in devs:
        if d.outputs is not None and len(d.outputs) > 1 and not compatible(d.outputs, cab):
            cab = d.outputs
        out.append(cab)
    return devs, out


def device_name(row: str, k: int) -> str:
    """Name of the k-th device (from the left) in a row called `row`. "F/H" alternates: F0, H0, F1, ..."""
    parts = [p.strip() for p in row.split("/") if p.strip()] or ["?"]
    letter, num = parts[k % len(parts)], k // len(parts)
    return f"{letter}{'_' if letter[-1].isdigit() else ''}{num}"


@dataclass
class Layout:
    path: Path
    layer: Tuple[int, int]
    layers: Dict[Tuple[int, int], int]         # every layer of the top cell: number of shapes
    devices: List[Device]                      # sorted by line, then column
    lines_y: List[float]                       # y of each row line (layout um), from the bottom
    row_names: List[str]
    draw: List[np.ndarray] = field(repr=False, default_factory=list)    # shapes of the layer (decimated)
    frame: List[np.ndarray] = field(repr=False, default_factory=list)   # other layers (die outline)
    full: List[np.ndarray] = field(repr=False, default_factory=list)    # shapes of the layer, every point (viewer)
    ignored: int = 0                           # groups that were not devices (labels)
    known: Optional[str] = None                # name of the KNOWN_LAYOUTS entry it matched

    def line_devices(self, i: int) -> List[Device]:
        return [d for d in self.devices if d.line == i]

    def by_name(self) -> Dict[str, Device]:
        return {d.name: d for d in self.devices}

    def name_rows(self, names: Sequence[str]) -> None:
        """Set the row names (one per line, from the bottom) and name every device."""
        names = [n.strip() for n in names]
        if len(names) != len(self.lines_y):
            raise ValueError(f"{len(self.lines_y)} row names are needed, one per row")
        for n in names:
            if not ROW_NAME_RE.match(n):
                raise ValueError(f"Row name '{n}': use letters, digits, - or _ ('F/H' for alternating rows)")
        dev_names = [device_name(names[d.line], d.col) for d in self.devices]
        dup = [n for n, c in collections.Counter(dev_names).items() if c > 1]
        if dup:
            raise ValueError(f"Two devices would both be called {', '.join(sorted(dup)[:4])}: give the rows "
                             "different names")
        self.row_names = names
        for d, n in zip(self.devices, dev_names):
            d.name = n

    def bounds(self) -> Tuple[float, float, float, float]:
        b = np.array([d.bbox for d in self.devices])
        return b[:, 0].min(), b[:, 1].min(), b[:, 2].max(), b[:, 3].max()

    def row_table(self) -> List[dict]:
        """One entry per row (bottom first): name, devices, gratings, rings, input grating, output fibres."""
        out = []
        for i, n in enumerate(self.row_names):
            devs = self.line_devices(i)
            uniq = lambda vals: sorted({v for v in vals}, key=lambda v: (v is None, v))
            grat = uniq(len(d.tips) for d in devs)
            rings = uniq(d.rings for d in devs)
            inp = uniq(d.input_grating for d in devs)
            outs = uniq(d.outputs for d in devs)
            out.append(dict(
                row=n, devices=len(devs), names=f"{devs[0].name}-{devs[-1].name}" if len(devs) > 1 else devs[0].name,
                gratings=" / ".join(str(v) for v in grat),
                rings=" / ".join("-" if v is None else str(v) for v in rings),
                parity=" / ".join(sorted({d.parity for d in devs if d.parity})),
                input=" / ".join(f"grating {v}" for v in inp),
                outputs=" / ".join(fibres_text(v) for v in outs)))
        return out

    def summary(self) -> str:
        rows = ", ".join(f"{n} ({len(self.line_devices(i))})" for i, n in enumerate(self.row_names))
        return (f"{len(self.devices)} devices in {len(self.lines_y)} rows: {rows}"
                + (f"; recognised as {self.known}" if self.known else "")
                + (f"; {self.ignored} small shapes ignored (labels)" if self.ignored else ""))


def _group_touching(bb: np.ndarray, tol: float) -> List[List[int]]:
    """Groups of boxes that overlap or come within tol of each other (directly or through others)."""
    n = len(bb)
    parent = list(range(n))

    def find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    order = np.argsort(bb[:, 0])
    x0, y0, x1, y1 = (bb[order, k] for k in range(4))
    for a in range(n):
        reach = x1[a] + tol
        b = a + 1
        while b < n and x0[b] <= reach:
            if y0[b] <= y1[a] + tol and y0[a] <= y1[b] + tol:
                ra, rb = find(order[a]), find(order[b])
                if ra != rb:
                    parent[ra] = rb
            b += 1
    groups: Dict[int, List[int]] = {}
    for i in range(n):
        groups.setdefault(find(i), []).append(i)
    return list(groups.values())


def enclosed_holes(polys: Sequence[np.ndarray], box: Tuple[float, float, float, float],
                   res: float = RING_RES_UM) -> Optional[List[Tuple[float, float, float]]]:
    """Regions fully enclosed by the shapes (area um2, width um, height um), found on a raster of `res` um
    (gaps narrower than that, like a ring's coupling gap, count as closed). None without Pillow."""
    try:
        from PIL import Image, ImageDraw
    except ImportError:
        return None
    x0, y0, x1, y1 = box
    W, H = int(math.ceil((x1 - x0) / res)) + 4, int(math.ceil((y1 - y0) / res)) + 4
    im = Image.new("1", (W, H), 0)
    dr = ImageDraw.Draw(im)
    for p in polys:
        q = (p - (x0, y0)) / res + 2.0
        dr.polygon([tuple(v) for v in q.tolist()], fill=1, outline=1)
    bg = ~np.array(im, dtype=bool)
    # connected background regions: runs per raster row, joined to overlapping runs of the row before
    parent: List[int] = []

    def find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    runs: List[Tuple[int, int, int]] = []
    prev: List[Tuple[int, int, int]] = []
    pad = np.zeros(W + 2, dtype=np.int8)
    for r in range(H):
        pad[1:-1] = bg[r]
        d = np.diff(pad)
        starts, ends = np.flatnonzero(d == 1).tolist(), (np.flatnonzero(d == -1) - 1).tolist()
        cur, j = [], 0
        for s, e in zip(starts, ends):
            k = len(parent)
            parent.append(k)
            runs.append((r, s, e))
            cur.append((s, e, k))
            while j < len(prev) and prev[j][1] < s:
                j += 1
            jj = j
            while jj < len(prev) and prev[jj][0] <= e:
                a, b = find(k), find(prev[jj][2])
                if a != b:
                    parent[a] = b
                jj += 1
        prev = cur
    comp: Dict[int, list] = {}
    for k, (r, s, e) in enumerate(runs):
        v = comp.setdefault(find(k), [0, r, r, s, e, False])
        v[0] += e - s + 1
        v[1], v[2], v[3], v[4] = min(v[1], r), max(v[2], r), min(v[3], s), max(v[4], e)
        if r in (0, H - 1) or s == 0 or e == W - 1:
            v[5] = True                                   # reaches the edge: outside, not enclosed
    return [(v[0] * res * res, (v[4] - v[3] + 1) * res, (v[2] - v[1] + 1) * res) for v in comp.values() if not v[5]]


def count_rings(polys: Sequence[np.ndarray], box: Tuple[float, float, float, float]) -> Optional[int]:
    """Rings of a device = enclosed holes at least RING_MIN_AREA_UM2 and RING_MIN_SIZE_UM wide and tall (a
    ring's inside; letters of the device's label have far smaller holes). None if it cannot be counted."""
    holes = enclosed_holes(polys, box)
    if holes is None:
        return None
    return sum(1 for a, w, h in holes if a >= RING_MIN_AREA_UM2 and min(w, h) >= RING_MIN_SIZE_UM)


def find_devices(polys: Sequence[np.ndarray]) -> Tuple[List[Device], int]:
    """Devices (unsorted, unnamed) in a list of shapes (Nx2 arrays, um), and how many groups were ignored.
    Rings are counted on devices with 4 gratings."""
    if not polys:
        return [], 0
    bb = np.array([[p[:, 0].min(), p[:, 1].min(), p[:, 0].max(), p[:, 1].max()] for p in polys])
    devices, ignored = [], 0
    for idx in _group_touching(bb, TOUCH_UM):
        b = bb[idx]
        box = (float(b[:, 0].min()), float(b[:, 1].min()), float(b[:, 2].max()), float(b[:, 3].max()))
        if box[3] - box[1] < MIN_DEVICE_HEIGHT_UM:
            ignored += 1
            continue
        y0 = box[1]
        low = [polys[i][polys[i][:, 1] <= y0 + LOW_BAND_UM] for i in idx if bb[i, 1] <= y0 + LOW_BAND_UM]
        xs = np.sort(np.concatenate(low)[:, 0])
        groups = np.split(xs, np.where(np.diff(xs) > GRATING_MERGE_UM)[0] + 1)
        tips = [(float((g.min() + g.max()) / 2), y0) for g in groups]
        if len(tips) < 2:
            ignored += 1
            continue
        rings = count_rings([polys[i] for i in idx], box) if len(tips) == 4 else None
        devices.append(Device(line=-1, col=-1, tips=tips, bbox=box, rings=rings))
    return devices, ignored


def arrange(devices: List[Device]) -> List[float]:
    """Sort devices into row lines (by grating y) and columns (by x); returns the y of each line."""
    devices.sort(key=lambda d: d.ref[1])
    lines: List[List[Device]] = []
    for d in devices:
        if lines and abs(d.ref[1] - lines[-1][0].ref[1]) <= LINE_TOL_UM:
            lines[-1].append(d)
        else:
            lines.append([d])
    ys = []
    for i, line in enumerate(lines):
        line.sort(key=lambda d: d.ref[0])
        for k, d in enumerate(line):
            d.line, d.col = i, k
        ys.append(float(np.mean([d.ref[1] for d in line])))
    devices.sort(key=lambda d: (d.line, d.col))
    return ys


def match_known(lines_y: Sequence[float], counts: Sequence[int]) -> Optional[dict]:
    offs = [y - lines_y[0] for y in lines_y]
    for k in KNOWN_LAYOUTS:
        if (len(k["offsets"]) == len(offs) and tuple(counts) == tuple(k["counts"])
                and all(abs(a - b) <= 5.0 for a, b in zip(offs, k["offsets"]))):
            return k
    return None


def default_row_names(n: int) -> List[str]:
    return [f"R{i + 1}" for i in range(n)]


def _decimate(p: np.ndarray) -> np.ndarray:
    step = max(1, len(p) // DRAW_MAX_POINTS)
    return p[::step] if step > 1 else p


def parse_layer(text: str) -> Optional[Tuple[int, int]]:
    """'2/0' -> (2, 0); 'auto' or '' -> None."""
    t = (text or "").strip().lower()
    if t in ("", "auto"):
        return None
    m = re.match(r"^(\d+)\s*(?:/\s*(\d+))?$", t)
    if not m:
        raise ValueError(f"Layer '{text}': write it as layer/datatype, e.g. 2/0, or auto")
    return int(m.group(1)), int(m.group(2) or 0)


def read_gds(path, layer: Optional[Tuple[int, int]] = None) -> Layout:
    """Read a GDS file and find its devices (see the module notes)."""
    if gdstk is None:
        raise LayoutError(f"Reading GDS files needs the gdstk package. In a command prompt: {INSTALL_HINT}")
    path = Path(path)
    try:
        lib = gdstk.read_gds(str(path))
    except Exception as e:                                   # noqa: BLE001 - shown to the user
        raise LayoutError(f"Could not read {path.name} as a GDS file ({e})") from None
    tops = [c for c in lib.top_level() if not c.name.startswith("$$$")]
    if not tops:
        raise LayoutError(f"{path.name} has no top cell")
    cell_polys = max(((c, c.get_polygons()) for c in tops), key=lambda cp: len(cp[1]))[1]
    um = lib.unit / 1e-6                                     # layout units -> um
    counts = collections.Counter((p.layer, p.datatype) for p in cell_polys)
    if not counts:
        raise LayoutError(f"{path.name}: the top cell is empty")
    if layer is None:
        layer = counts.most_common(1)[0][0]
    elif layer not in counts:
        raise LayoutError(f"{path.name} has nothing on layer {layer[0]}/{layer[1]} (layers: "
                          + ", ".join(f"{l}/{d}" for l, d in sorted(counts)) + ")")
    polys = [np.asarray(p.points, dtype=float) * um for p in cell_polys if (p.layer, p.datatype) == layer]
    others = [np.asarray(p.points, dtype=float) * um for p in cell_polys if (p.layer, p.datatype) != layer]
    devices, ignored = find_devices(polys)
    if not devices:
        raise LayoutError(f"No devices with gratings found on layer {layer[0]}/{layer[1]} of {path.name}")
    ys = arrange(devices)
    counts_per_line = [sum(1 for d in devices if d.line == i) for i in range(len(ys))]
    known = match_known(ys, counts_per_line)
    lay = Layout(path=path, layer=layer, layers=dict(counts), devices=devices, lines_y=ys,
                 row_names=[], draw=[_decimate(p) for p in polys],
                 frame=[_decimate(p) for p in others] if len(others) <= 50 else [], full=polys,
                 ignored=ignored, known=known["name"] if known else None)
    lay.name_rows(list(known["rows"]) if known else default_row_names(len(ys)))
    return lay


def run_order(devices: Sequence[Device], snake: bool = True) -> List[Device]:
    """Row by row from the bottom of the layout; with snake, every other row is taken right to left."""
    out: List[Device] = []
    flip = False
    for line in sorted({d.line for d in devices}):
        row = sorted((d for d in devices if d.line == line), key=lambda d: d.col, reverse=snake and flip)
        out.extend(row)
        flip = not flip
    return out


# ------------------------------------------------------------ calibration --
@dataclass
class Transform:
    """stage = c * z + t with z = the layout point as a complex number (x negated first if mirrored)."""
    c: complex
    t: complex
    mirrored: bool

    def to_stage(self, g: XY) -> XY:
        s = self.c * complex(-g[0] if self.mirrored else g[0], g[1]) + self.t
        return s.real, s.imag

    def to_layout(self, s: XY) -> XY:
        z = (complex(s[0], s[1]) - self.t) / self.c
        return (-z.real if self.mirrored else z.real), z.imag

    @property
    def scale(self) -> float:
        return abs(self.c)

    @property
    def angle_deg(self) -> float:
        return math.degrees(math.atan2(self.c.imag, self.c.real))

    def axes_text(self) -> str:
        """How the layout's +x and +y run on the stage, e.g. 'layout +x = stage +X, layout +y = stage -Y'."""
        def along(v: complex) -> str:
            ax = "X" if abs(v.real) >= abs(v.imag) else "Y"
            comp = v.real if ax == "X" else v.imag
            return f"stage {'+' if comp > 0 else '-'}{ax}"
        ex = self.c * complex(-1 if self.mirrored else 1, 0)
        ey = self.c * complex(0, 1)
        return f"layout +x runs along {along(ex)}, layout +y along {along(ey)}"


@dataclass
class Fit:
    transform: Transform
    residuals: List[float]          # um, one per calibration point
    mirror_found: bool              # True: this fit decided "mirrored" itself (3+ points not on one line)
    notes: List[str]
    warnings: List[str]

    @property
    def worst(self) -> float:
        return max(self.residuals) if self.residuals else 0.0

    @property
    def rms(self) -> float:
        return float(np.sqrt(np.mean(np.square(self.residuals)))) if self.residuals else 0.0


def _collinear(pts: np.ndarray) -> bool:
    if len(pts) < 3:
        return True
    sv = np.linalg.svd(pts - pts.mean(axis=0), compute_uv=False)
    return sv[1] < 0.05 * sv[0]


def _fit_one(G: np.ndarray, S: np.ndarray, mirrored: bool) -> Tuple[Transform, np.ndarray]:
    zg = (-G[:, 0] if mirrored else G[:, 0]) + 1j * G[:, 1]
    zs = S[:, 0] + 1j * S[:, 1]
    dg, ds = zg - zg.mean(), zs - zs.mean()
    c = complex(np.sum(np.conj(dg) * ds) / np.sum(np.abs(dg) ** 2))
    t = complex(zs.mean() - c * zg.mean())
    return Transform(c, t, mirrored), np.abs(c * zg + t - zs)


WARN_RESIDUAL_UM = 5.0      # a calibration point this far from the fit: warn (optimizer / alignment off)
BAD_RESIDUAL_UM = 50.0      # this far: probably the wrong device; refused
WARN_SCALE = 0.01           # scale off by more than 1 %: warn
WARN_SPAN_UM = 2000.0       # calibration devices closer together than this: warn (rotation less certain)


def fit_transform(layout_pts: Sequence[XY], stage_pts: Sequence[XY], names: Sequence[str] = (),
                  mirrored: Optional[bool] = None) -> Fit:
    """Stage mapping from calibration points. `mirrored`: what an earlier 3-point calibration found
    (None = not known yet); only used when these points cannot tell."""
    G, S = np.asarray(layout_pts, float).reshape(-1, 2), np.asarray(stage_pts, float).reshape(-1, 2)
    names = list(names) or [f"point {i + 1}" for i in range(len(G))]
    if len(G) < 2:
        raise CalibrationError("At least 2 calibration devices are needed (3 the first time, not on one row)")
    span = max(float(np.hypot(*(a - b))) for i, a in enumerate(G) for b in G[i + 1:])
    if span < 200.0:
        raise CalibrationError(f"The calibration devices are only {span:.0f} µm apart on the layout: pick "
                               "devices far apart (e.g. the first and last of a row and one in another row)")
    notes: List[str] = []
    if _collinear(G):
        if mirrored is None:
            raise CalibrationError(
                "These devices are all on one line, which cannot tell whether the stage's X or Y runs the other "
                "way from the layout. Add a device in another row (e.g. E0 or E5) once; the answer is then kept "
                "for later chips.")
        tr, res = _fit_one(G, S, mirrored)
        found = False
        notes.append(f"{'mirrored' if mirrored else 'not mirrored'} (from an earlier 3-device calibration)")
    else:
        a, ra = _fit_one(G, S, False)
        b, rb = _fit_one(G, S, True)
        (tr, res), found = ((a, ra) if ra.max() <= rb.max() else (b, rb)), True
        if mirrored is not None and tr.mirrored != mirrored:
            notes.append("the stage directions differ from the earlier calibration (were the motors or "
                         "their direction settings changed?)")
    warnings: List[str] = []
    worst_i = int(np.argmax(res))
    if res[worst_i] > BAD_RESIDUAL_UM:
        raise CalibrationError(
            f"The calibration points do not fit the layout: {names[worst_i]} is {res[worst_i]:.0f} µm from where "
            "the others put it. Check that each point was taken with the fibre on the device it is named as "
            "(a neighbour is 250 or 1000 µm away), then remove and retake the wrong one.")
    if len(G) == 2 or (len(G) == 3 and _collinear(G)):
        notes.append("no cross-check with this few devices (a third one would show a misaligned point)")
    if res[worst_i] > WARN_RESIDUAL_UM:
        warnings.append(f"{names[worst_i]} is {res[worst_i]:.1f} µm off the fit: re-optimize there and retake it "
                        "if that is more than the optimizer can walk (30 µm)")
    if span < WARN_SPAN_UM:
        warnings.append(f"the calibration devices are only {span:.0f} µm apart: devices farther apart (corners of the "
                        "chip) predict the far devices better")
    if abs(tr.scale - 1) > WARN_SCALE:
        warnings.append(f"stage/layout scale is {tr.scale:.4f} (expected ~1): check the device names of the "
                        "calibration points")
    return Fit(tr, [float(r) for r in res], found, notes, warnings)


# ----------------------------------------------------------------- height --
def fit_plane(layout_pts: Sequence[XY], z: Sequence[float]) -> Optional[Tuple[float, float, float]]:
    """z = a*x + b*y + c through the readings (least squares), or None with < 3 points / all on one line."""
    G = np.asarray(layout_pts, float).reshape(-1, 2)
    if len(G) < 3 or _collinear(G):
        return None
    A = np.column_stack([G, np.ones(len(G))])
    a, b, c = np.linalg.lstsq(A, np.asarray(z, float), rcond=None)[0]
    return float(a), float(b), float(c)


def plane_z(plane: Tuple[float, float, float], g: XY) -> float:
    return plane[0] * g[0] + plane[1] * g[1] + plane[2]


# ------------------------------------------------------------------- area --
@dataclass
class Area:
    """A rectangle in layout coordinates that automatic moves stay inside."""
    x0: float
    y0: float
    x1: float
    y1: float

    def contains(self, g: XY, tol: float = 1e-6) -> bool:
        return self.x0 - tol <= g[0] <= self.x1 + tol and self.y0 - tol <= g[1] <= self.y1 + tol

    def corners(self) -> List[XY]:
        return [(self.x0, self.y0), (self.x1, self.y0), (self.x1, self.y1), (self.x0, self.y1)]

    def text(self) -> str:
        return (f"x {self.x0:.0f} to {self.x1:.0f} µm, y {self.y0:.0f} to {self.y1:.0f} µm "
                f"({self.x1 - self.x0:.0f} x {self.y1 - self.y0:.0f} µm)")


def area_around(points: Sequence[XY], margin_um: float) -> Area:
    P = np.asarray(points, float).reshape(-1, 2)
    return Area(float(P[:, 0].min() - margin_um), float(P[:, 1].min() - margin_um),
                float(P[:, 0].max() + margin_um), float(P[:, 1].max() + margin_um))


def plan_move(tr: Transform, area: Area, frm: XY, to: XY) -> str:
    """'XY' (X moves first) or 'YX' for a single stage move frm -> to whose target and path corner stay inside
    `area`. Raises UnsafeMove if neither does (plan_path can then split the move)."""
    if not area.contains(tr.to_layout(to)):
        g = tr.to_layout(to)
        raise UnsafeMove(f"the target (layout {g[0]:.0f}, {g[1]:.0f} µm) is outside the allowed area "
                         f"({area.text()})")
    for order, corner in (("XY", (to[0], frm[1])), ("YX", (frm[0], to[1]))):
        if area.contains(tr.to_layout(corner)):
            return order
    raise UnsafeMove("both ways of making this move (X first or Y first) would pass outside the allowed area "
                     f"({area.text()})")


MAX_PATH_STEPS = 64


def plan_path(tr: Transform, area: Area, frm: XY, to: XY) -> List[Tuple[str, XY]]:
    """Waypoints [(order, stage point), ...] for a stage move frm -> to that stays inside `area`. One step
    when an X-then-Y (or Y-then-X) move stays inside; otherwise the move is split into a staircase of 2, 4,
    ... equal steps (each an L) that follows the straight line closely enough. Raises UnsafeMove if the
    target is outside the area or even MAX_PATH_STEPS steps would leave it."""
    if not area.contains(tr.to_layout(to)):
        g = tr.to_layout(to)
        raise UnsafeMove(f"the target (layout {g[0]:.0f}, {g[1]:.0f} µm) is outside the allowed area "
                         f"({area.text()})")
    n = 1
    while n <= MAX_PATH_STEPS:
        steps, here = [], frm
        for k in range(1, n + 1):
            nxt = to if k == n else (frm[0] + (to[0] - frm[0]) * k / n, frm[1] + (to[1] - frm[1]) * k / n)
            try:
                steps.append((plan_move(tr, area, here, nxt), nxt))
            except UnsafeMove:
                break
            here = nxt
        else:
            return steps
        n *= 2
    raise UnsafeMove(f"this move cannot be made in X and Y steps without leaving the allowed area ({area.text()})")


# ---------------------------------------------------------------- profile --
@dataclass
class CalPoint:
    device: str
    stage: XY                       # stage position (um) with the fibre optimized on the device
    z: Optional[float] = None       # fibre height reading there (um, optional)
    when: str = ""
    homed: bool = False             # both axes were homed when it was taken (absolute positions)

    def to_json(self) -> dict:
        return dict(device=self.device, x_um=round(self.stage[0], 3), y_um=round(self.stage[1], 3),
                    z_um=self.z, when=self.when, homed=self.homed)

    @staticmethod
    def from_json(d: dict) -> "CalPoint":
        return CalPoint(str(d["device"]), (float(d["x_um"]), float(d["y_um"])),
                        None if d.get("z_um") is None else float(d["z_um"]), str(d.get("when", "")),
                        bool(d.get("homed", False)))


def now_text() -> str:
    return datetime.now().strftime("%Y-%m-%d %H:%M")


def profile_path(folder: Path, gds: Path) -> Path:
    return Path(folder) / f"{Path(gds).stem}.json"


def load_profile(path: Path) -> dict:
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def save_profile(path: Path, layout: Layout, points: Sequence[CalPoint], **extra) -> None:
    data = dict(gds=str(layout.path), layer=f"{layout.layer[0]}/{layout.layer[1]}", ref=REF_VERSION,
                row_names=list(layout.row_names), calibration=[p.to_json() for p in points], **extra)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2), encoding="utf-8")
