"""
Look of LN Chip Automation: colours, fonts and a ttk theme with rounded widgets.

The rounded buttons, fields, cards, tabs and progress bars are small images drawn here with Pillow
(installed with matplotlib) and used as ttk image elements, so no extra package is needed. Without
Pillow the window falls back to a flat theme with the same colours.
"""
from __future__ import annotations

import sys
import time
import tkinter as tk
from tkinter import font as tkfont
from tkinter import ttk
from typing import Dict, Optional

# ----------------------------------------------------------------- palette --
BG = "#eef1f7"          # window background
SURFACE = "#ffffff"     # cards
SURFACE_2 = "#f6f8fc"   # inner panels, table stripes
BORDER = "#dde3ee"
BORDER_STRONG = "#c5cedd"
INK = "#1d2433"
MUTED = "#6b7487"
FAINT = "#9aa3b5"

ACCENT = "#4361ee"      # primary (buttons, selection, active step)
ACCENT_DARK = "#2f49c8"
ACCENT_SOFT = "#e6ebff"
ACCENT_2 = "#7b4dde"    # header gradient end
GREEN = "#1f9d55"
GREEN_SOFT = "#e3f6ec"
AMBER = "#d98a00"
AMBER_SOFT = "#fff3dc"
RED = "#e03e3e"
RED_SOFT = "#fde8e8"
TEAL = "#00897b"        # odd number of rings
PURPLE = "#8e3fbf"      # even number of rings
MAGENTA = "#d6336c"     # the fibre
ORANGE = "#f08c00"      # calibration stars
CYAN = "#0b7285"


def mix(a: str, b: str, t: float) -> str:
    """Colour between a and b (t = 0 -> a, 1 -> b)."""
    pa = [int(a[i:i + 2], 16) for i in (1, 3, 5)]
    pb = [int(b[i:i + 2], 16) for i in (1, 3, 5)]
    return "#" + "".join(f"{round(x + (y - x) * t):02x}" for x, y in zip(pa, pb))


def family() -> str:
    """A clean UI font that exists on this machine."""
    have = set(tkfont.families())
    for f in ("Segoe UI", "Inter", "SF Pro Text", "Helvetica Neue", "Noto Sans", "DejaVu Sans", "Arial"):
        if f in have:
            return f
    return tkfont.nametofont("TkDefaultFont").actual("family")


def mono() -> str:
    have = set(tkfont.families())
    for f in ("Cascadia Mono", "Consolas", "JetBrains Mono", "DejaVu Sans Mono", "Courier New"):
        if f in have:
            return f
    return "TkFixedFont"


# ------------------------------------------------------------------ images --
_KEEP: list = []                     # PhotoImages must stay referenced


def _pil():
    try:
        from PIL import Image, ImageDraw, ImageFilter
        return Image, ImageDraw, ImageFilter
    except ImportError:
        return None


def _photo(img) -> tk.PhotoImage:
    import base64
    import io
    buf = io.BytesIO()
    img.save(buf, "PNG")
    ph = tk.PhotoImage(data=base64.b64encode(buf.getvalue()))
    _KEEP.append(ph)
    return ph


def _rgba(c: str, a: int = 255) -> tuple:
    return int(c[1:3], 16), int(c[3:5], 16), int(c[5:7], 16), a


def rounded_image(w: int, h: int, r: int, fill: str, border: Optional[str] = None, bw: float = 1.0,
                  shadow: int = 0, shadow_alpha: int = 22, ss: int = 4):
    """A rounded rectangle (Pillow image, RGBA), anti-aliased by drawing ss times bigger. `shadow` px of soft
    shadow around it (the rectangle itself is then w - 2*shadow wide)."""
    Image, ImageDraw, ImageFilter = _pil()
    W, H = w * ss, h * ss
    img = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    s = shadow * ss
    if shadow:
        sh = Image.new("RGBA", (W, H), (0, 0, 0, 0))
        ImageDraw.Draw(sh).rounded_rectangle((s, s + ss, W - s - 1, H - s - 1 + ss), r * ss,
                                             fill=(30, 40, 70, shadow_alpha))
        img = Image.alpha_composite(img, sh.filter(ImageFilter.GaussianBlur(shadow * ss * 0.55)))
    d = ImageDraw.Draw(img)
    box = (s, s, W - s - 1, H - s - 1)
    if border:
        d.rounded_rectangle(box, r * ss, fill=_rgba(border))
        b = bw * ss
        d.rounded_rectangle((box[0] + b, box[1] + b, box[2] - b, box[3] - b), max(r * ss - b, 0), fill=_rgba(fill))
    else:
        d.rounded_rectangle(box, r * ss, fill=_rgba(fill))
    return img.resize((w, h), Image.LANCZOS)


def rounded(w: int, h: int, r: int, fill: str, border: Optional[str] = None, bw: float = 1.0, shadow: int = 0,
            shadow_alpha: int = 22, edge: Optional[tuple] = None, grow: Optional[tuple] = None) -> tk.PhotoImage:
    """grow=(W, H) with edge=(bx, by) = the element's -border: the image enlarged to W x H by repeating its middle
    part (see _grow), for elements Tk stretches."""
    img = rounded_image(w, h, r, fill, border, bw, shadow, shadow_alpha)
    if grow and edge:
        img = _grow(img, edge[0], edge[1], *grow)
    return _photo(img)


def _grow(img, bx: int, by: int, W: int, H: int):
    """Speed: Tk stretches an image element by TILING its middle part (the part inside the -border) over the
    widget, one small copy at a time. A 48 x 48 card image (16 px middle) over an 800 x 700 card is ~2000 copies,
    each with alpha blending, every time the card is redrawn (300-500 ms per step change). This makes the image
    W x H with the middle and the edges already repeated exactly as Tk would repeat them, so the result on screen
    is identical, drawn in 1-4 copies. The element keeps its old minimum size (width / height options)."""
    Image = _pil()[0]
    w, h = img.size
    W, H = max(W, w), max(H, h)
    if (W, H) == (w, h):
        return img
    out = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    cols = [(0, bx, 0, bx), (bx, w - bx, bx, W - bx), (w - bx, w, W - bx, W)]
    rows = [(0, by, 0, by), (by, h - by, by, H - by), (h - by, h, H - by, H)]
    for sx0, sx1, dx0, dx1 in cols:
        for sy0, sy1, dy0, dy1 in rows:
            if sx1 <= sx0 or sy1 <= sy0 or dx1 <= dx0 or dy1 <= dy0:
                continue
            piece = img.crop((sx0, sy0, sx1, sy1))
            pw, ph = piece.size
            for y in range(dy0, dy1, ph):                      # repeat from the top left, as Tk does
                for x in range(dx0, dx1, pw):
                    out.paste(piece.crop((0, 0, min(pw, dx1 - x), min(ph, dy1 - y))), (x, y))
    return out


def _gap(img, gap: int = 7):
    """The indicator with transparent space on its right (the gap to its text)."""
    Image = _pil()[0]
    out = Image.new("RGBA", (img.width + gap, img.height), (0, 0, 0, 0))
    out.paste(img, (0, 0))
    return out


def _check_image(on: bool, disabled: bool = False, size: int = 18) -> tk.PhotoImage:
    Image, ImageDraw, _ = _pil()
    ss = 4
    base = rounded_image(size, size, 5, (mix(ACCENT, "#ffffff", 0.45) if disabled else ACCENT) if on else SURFACE,
                         None if on else (BORDER if disabled else BORDER_STRONG), 1.4)
    if on:
        big = Image.new("RGBA", (size * ss, size * ss), (0, 0, 0, 0))
        d = ImageDraw.Draw(big)
        pts = [(0.27, 0.53), (0.44, 0.69), (0.74, 0.34)]
        d.line([(x * size * ss, y * size * ss) for x, y in pts], fill=(255, 255, 255, 255), width=int(2.2 * ss),
               joint="curve")
        base = Image.alpha_composite(base, big.resize((size, size), Image.LANCZOS))
    return _photo(_gap(base))


def _radio_image(on: bool, disabled: bool = False, size: int = 18) -> tk.PhotoImage:
    Image, ImageDraw, _ = _pil()
    ss = 4
    img = Image.new("RGBA", (size * ss, size * ss), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    S = size * ss - 1
    col = mix(ACCENT, "#ffffff", 0.45) if disabled else ACCENT
    if on:
        d.ellipse((0, 0, S, S), fill=_rgba(col))
        k = S * 0.32
        d.ellipse((k, k, S - k, S - k), fill=_rgba("#ffffff"))
    else:
        d.ellipse((0, 0, S, S), fill=_rgba(BORDER if disabled else BORDER_STRONG))
        b = 1.4 * ss
        d.ellipse((b, b, S - b, S - b), fill=_rgba(SURFACE))
    return _photo(_gap(img.resize((size, size), Image.LANCZOS)))


def _arrow_image(color: str = MUTED, size: int = 12) -> tk.PhotoImage:
    Image, ImageDraw, _ = _pil()
    ss = 4
    img = Image.new("RGBA", (size * ss, size * ss), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    S = size * ss
    d.line([(S * 0.22, S * 0.38), (S * 0.5, S * 0.64), (S * 0.78, S * 0.38)], fill=_rgba(color), width=int(1.8 * ss),
           joint="curve")
    return _photo(img.resize((size, size), Image.LANCZOS))


# ------------------------------------------------------------------- theme --
FONTS: Dict[str, tuple] = {}


def apply(root: tk.Tk) -> bool:
    """Style every ttk widget of the program. Returns False (flat colours only) if Pillow is missing."""
    fam, mon = family(), mono()
    base = 10
    for name, spec in (("TkDefaultFont", (fam, base)), ("TkTextFont", (fam, base)), ("TkMenuFont", (fam, base)),
                       ("TkHeadingFont", (fam, base, "bold")), ("TkCaptionFont", (fam, base)),
                       ("TkTooltipFont", (fam, base - 1)), ("TkFixedFont", (mon, base - 1))):
        try:
            f = tkfont.nametofont(name)
            f.configure(family=spec[0], size=spec[1], weight=spec[2] if len(spec) > 2 else "normal")
        except tk.TclError:
            pass
    FONTS.update(base=(fam, base), small=(fam, base - 1), bold=(fam, base, "bold"), head=(fam, base + 1, "bold"),
                 title=(fam, base + 4, "bold"), big=(fam, 22, "bold"), dev=(fam, 20, "bold"), mono=(mon, base),
                 mono_small=(mon, base - 1), step=(fam, base, "bold"))
    root.configure(bg=BG)
    root.option_add("*TCombobox*Listbox.background", SURFACE)
    root.option_add("*TCombobox*Listbox.foreground", INK)
    root.option_add("*TCombobox*Listbox.selectBackground", ACCENT_SOFT)
    root.option_add("*TCombobox*Listbox.selectForeground", INK)
    root.option_add("*TCombobox*Listbox.font", FONTS["base"])
    root.option_add("*TCombobox*Listbox.relief", "flat")
    root.option_add("*Menu.background", SURFACE)
    root.option_add("*Toplevel.background", SURFACE)
    root.option_add("*Text.selectBackground", ACCENT_SOFT)

    st = ttk.Style(root)
    have_img = _pil() is not None
    try:
        if have_img and "chipauto" not in st.theme_names():
            st.theme_create("chipauto", parent="clam")      # own theme: its image elements never clash with clam's
        st.theme_use("chipauto" if have_img else "clam")
    except tk.TclError:
        have_img = False
        try:
            st.theme_use("clam")
        except tk.TclError:
            pass
    st.configure(".", background=SURFACE, foreground=INK, font=FONTS["base"], bordercolor=BORDER,
                 lightcolor=SURFACE, darkcolor=SURFACE, troughcolor=SURFACE_2, focuscolor=ACCENT,
                 selectbackground=ACCENT_SOFT, selectforeground=INK, insertcolor=INK, fieldbackground=SURFACE)
    st.map(".", foreground=[("disabled", FAINT)])
    # frames / labels: white (on cards) by default; App.* = on the window background
    st.configure("TFrame", background=SURFACE)
    st.configure("App.TFrame", background=BG)
    st.configure("Card.TFrame", background=SURFACE)
    st.configure("TLabel", background=SURFACE, foreground=INK)
    st.configure("App.TLabel", background=BG, foreground=INK)
    st.configure("AppHint.TLabel", background=BG, foreground=MUTED, font=FONTS["small"])
    st.configure("Card.TLabel", background=SURFACE)
    for name, kw in (("Hint", dict(foreground=MUTED, font=FONTS["small"])), ("CardHint", dict(foreground=MUTED, font=FONTS["small"])),
                     ("Head", dict(font=FONTS["bold"])), ("CardHead", dict(font=FONTS["head"])),
                     ("CardTitle", dict(font=FONTS["title"])), ("Dev", dict(font=FONTS["dev"])),
                     ("Big", dict(font=FONTS["big"], foreground=INK)), ("Pos", dict(font=FONTS["mono"])),
                     ("CardMono", dict(font=FONTS["mono_small"], foreground=MUTED)),
                     ("Ok", dict(foreground=GREEN)), ("Bad", dict(foreground=RED)), ("Warn", dict(foreground=AMBER)),
                     ("Info", dict(foreground=ACCENT))):
        st.configure(f"{name}.TLabel", background=SURFACE, **kw)
    st.configure("TSeparator", background=BORDER)
    st.configure("TCheckbutton", background=SURFACE, foreground=INK, focuscolor=SURFACE, padding=(2, 2))
    st.configure("TRadiobutton", background=SURFACE, foreground=INK, focuscolor=SURFACE, padding=(2, 2))
    st.map("TCheckbutton", background=[("active", SURFACE)])
    st.map("TRadiobutton", background=[("active", SURFACE)])

    if have_img:
        _image_elements(st)
    else:                                                    # flat fallback with the same colours
        st.configure("TButton", background=SURFACE_2, padding=(12, 6), relief="flat")
        st.configure("Accent.TButton", background=ACCENT, foreground="white")
        st.configure("Danger.TButton", background=RED, foreground="white")
        st.configure("TLabelframe", background=SURFACE, bordercolor=BORDER, relief="solid")
        st.configure("TLabelframe.Label", background=SURFACE, foreground=INK, font=FONTS["head"])

    # treeview
    st.configure("Treeview", background=SURFACE, fieldbackground=SURFACE, foreground=INK, rowheight=25,
                 bordercolor=BORDER, lightcolor=SURFACE, darkcolor=SURFACE, borderwidth=0, font=FONTS["base"])
    st.map("Treeview", background=[("selected", ACCENT_SOFT)], foreground=[("selected", INK)])
    st.configure("Treeview.Heading", background=SURFACE_2, foreground=MUTED, font=(FONTS["small"][0], FONTS["small"][1], "bold"),
                 relief="flat", bordercolor=BORDER, lightcolor=SURFACE_2, darkcolor=SURFACE_2, padding=(6, 4))
    st.map("Treeview.Heading", background=[("active", ACCENT_SOFT)])
    st.layout("Treeview", [("Treeview.treearea", {"sticky": "nswe"})])
    # scrollbar: slim
    st.configure("Vertical.TScrollbar", background=BORDER, troughcolor=SURFACE, bordercolor=SURFACE,
                 lightcolor=BORDER, darkcolor=BORDER, arrowcolor=MUTED, gripcount=0, arrowsize=12, relief="flat")
    st.map("Vertical.TScrollbar", background=[("active", BORDER_STRONG)])
    # notebook: the steps bar replaces the tabs
    st.configure("Step.TNotebook", background=SURFACE, borderwidth=0, tabmargins=0, padding=0)
    st.layout("Step.TNotebook.Tab", [])
    st.configure("TNotebook", background=SURFACE, borderwidth=0)
    return have_img


def _image_elements(st: ttk.Style) -> None:
    """Rounded buttons, fields, cards, check boxes, radio buttons and progress bars."""
    # buttons
    def btn(name: str, fill: str, hover: str, press: str, border: Optional[str], dis_fill: str, dis_border: Optional[str],
            fg: str, dis_fg: str, r: int = 8, pad=(14, 6), bg: str = SURFACE):
        e = (r + 2, r + 2)
        imgs = {k: rounded(40, 32, r, f, b, edge=e, grow=(420, 96))
                for k, (f, b) in dict(n=(fill, border), h=(hover, border), p=(press, border),
                                      d=(dis_fill, dis_border)).items()}
        el = f"{name}.bg"
        st.element_create(el, "image", imgs["n"], ("disabled", imgs["d"]), ("pressed", imgs["p"]),
                          ("active", imgs["h"]), border=e, padding=(0, 0), sticky="nsew", width=40, height=32)
        style = f"{name}.TButton" if name != "Btn" else "TButton"
        st.layout(style, [(el, {"sticky": "nsew", "children": [
            ("Button.padding", {"sticky": "nsew", "children": [("Button.label", {"sticky": "nsew"})]})]})])
        st.configure(style, padding=pad, foreground=fg, background=bg, anchor="center", font=FONTS["base"])
        st.map(style, foreground=[("disabled", dis_fg)], background=[("active", bg)])
    btn("Btn", SURFACE, "#f4f7ff", "#e8eefc", BORDER_STRONG, "#f6f7fa", BORDER, INK, FAINT)
    btn("Accent", ACCENT, mix(ACCENT, "#ffffff", 0.14), ACCENT_DARK, None, "#b9c4f4", None, "#ffffff", "#f4f6ff")
    btn("Danger", RED, mix(RED, "#ffffff", 0.14), mix(RED, "#000000", 0.15), None, "#f2c2c2", None, "#ffffff",
        "#fff4f4")
    btn("DangerSoft", RED_SOFT, mix(RED_SOFT, RED, 0.12), mix(RED_SOFT, RED, 0.22), mix(RED_SOFT, RED, 0.35),
        "#f6f7fa", BORDER, RED, FAINT)
    btn("Ghost", SURFACE, ACCENT_SOFT, mix(ACCENT_SOFT, ACCENT, 0.15), None, SURFACE, None, ACCENT, FAINT)
    # header buttons (on the gradient's violet end)
    hb = mix(ACCENT_2, ACCENT, 0.12)
    btn("HeaderStop", RED, mix(RED, "#ffffff", 0.14), mix(RED, "#000000", 0.15), "#ffffff", mix(hb, "#ffffff", 0.25),
        mix(hb, "#ffffff", 0.4), "#ffffff", mix(hb, "#ffffff", 0.6), bg=hb, pad=(12, 5))
    btn("HeaderSoft", mix(hb, "#ffffff", 0.18), mix(hb, "#ffffff", 0.3), mix(hb, "#ffffff", 0.08), mix(hb, "#ffffff", 0.5),
        mix(hb, "#ffffff", 0.1), None, "#ffffff", mix(hb, "#ffffff", 0.5), bg=hb, pad=(12, 5))
    st.configure("HeaderStop.TButton", font=FONTS["bold"])
    st.configure("Run.TButton", font=FONTS["head"])
    st.layout("Run.TButton", st.layout("Accent.TButton"))
    st.configure("Run.TButton", padding=(22, 9), foreground="#ffffff")
    st.map("Run.TButton", foreground=[("disabled", "#f4f6ff")])
    st.configure("Arrow.TButton", padding=(8, 7))
    # toggle (segmented) radio buttons
    tg = dict(edge=(10, 10), grow=(320, 90))
    on = rounded(40, 30, 8, ACCENT, **tg)
    off = rounded(40, 30, 8, SURFACE, BORDER_STRONG, **tg)
    hov = rounded(40, 30, 8, "#f4f7ff", BORDER_STRONG, **tg)
    st.element_create("Toggle.bg", "image", off, ("selected", on), ("active", hov), border=(10, 10), padding=(0, 0),
                      sticky="nsew", width=40, height=30)
    st.layout("Toggle.TRadiobutton", [("Toggle.bg", {"sticky": "nsew", "children": [
        ("Radiobutton.padding", {"sticky": "nsew", "children": [("Radiobutton.label", {"sticky": "nsew"})]})]})])
    st.configure("Toggle.TRadiobutton", padding=(14, 5), anchor="center", background=SURFACE)
    st.map("Toggle.TRadiobutton", foreground=[("selected", "#ffffff"), ("disabled", FAINT)],
           background=[("active", SURFACE)])

    # entry / combobox fields
    fg_ = dict(edge=(8, 8), grow=(720, 84))
    f_n = rounded(30, 28, 7, SURFACE, BORDER_STRONG, **fg_)
    f_f = rounded(30, 28, 7, SURFACE, ACCENT, 1.6, **fg_)
    f_d = rounded(30, 28, 7, SURFACE_2, BORDER, **fg_)
    f_ro = rounded(30, 28, 7, SURFACE_2, BORDER_STRONG, **fg_)
    st.element_create("Field.bg", "image", f_n, ("disabled", f_d), ("focus", f_f), border=(8, 8), padding=(0, 0),
                      sticky="nsew", width=30, height=28)
    st.layout("TEntry", [("Field.bg", {"sticky": "nsew", "children": [
        ("Entry.padding", {"sticky": "nsew", "children": [("Entry.textarea", {"sticky": "nsew"})]})]})])
    st.configure("TEntry", padding=(8, 4), foreground=INK, background=SURFACE, fieldbackground=SURFACE)
    st.map("TEntry", foreground=[("disabled", FAINT)])
    st.element_create("Combo.bg", "image", f_n, ("disabled", f_d), ("focus", f_f), ("readonly", f_ro),
                      border=(8, 8), padding=(0, 0), sticky="nsew", width=30, height=28)
    arrow = _arrow_image()
    st.element_create("Combo.arrow", "image", arrow, sticky="e", padding=(0, 0, 8, 0))
    st.layout("TCombobox", [("Combo.bg", {"sticky": "nsew", "children": [
        ("Combo.arrow", {"side": "right", "sticky": "ns"}),
        ("Combobox.padding", {"sticky": "nsew", "children": [("Combobox.textarea", {"sticky": "nsew"})]})]})])
    st.configure("TCombobox", padding=(8, 4), foreground=INK, background=SURFACE, fieldbackground=SURFACE,
                 arrowsize=12)
    st.map("TCombobox", fieldbackground=[("readonly", SURFACE_2)], foreground=[("disabled", FAINT)],
           selectbackground=[("readonly", SURFACE_2)], selectforeground=[("readonly", INK)])

    # check boxes and radio buttons
    ck = {k: _check_image(*k) for k in ((False, False), (True, False), (False, True), (True, True))}
    st.element_create("Check.ind", "image", ck[(False, False)], ("disabled", "selected", ck[(True, True)]),
                      ("disabled", ck[(False, True)]), ("selected", ck[(True, False)]), sticky="w")
    st.layout("TCheckbutton", [("Checkbutton.padding", {"sticky": "nsew", "children": [
        ("Check.ind", {"side": "left", "sticky": ""}),
        ("Checkbutton.label", {"side": "left", "sticky": "nsew"})]})])
    st.configure("TCheckbutton", padding=(0, 2, 4, 2), compound="left")
    rd = {k: _radio_image(*k) for k in ((False, False), (True, False), (False, True), (True, True))}
    st.element_create("Radio.ind", "image", rd[(False, False)], ("disabled", "selected", rd[(True, True)]),
                      ("disabled", rd[(False, True)]), ("selected", rd[(True, False)]), sticky="w")
    st.layout("TRadiobutton", [("Radiobutton.padding", {"sticky": "nsew", "children": [
        ("Radio.ind", {"side": "left", "sticky": ""}),
        ("Radiobutton.label", {"side": "left", "sticky": "nsew"})]})])
    st.configure("TRadiobutton", padding=(0, 2, 4, 2))
    st.configure("Checkbutton.label", padding=(6, 0, 0, 0))
    st.configure("TCheckbutton", indicatormargin=0)

    # cards: Card.TFrame and every labelframe (title inside the card)
    card = rounded(48, 48, 12, SURFACE, BORDER, 1.0, shadow=4, shadow_alpha=26, edge=(16, 16), grow=(960, 960))
    st.element_create("Card.bg", "image", card, border=(16, 16), padding=(0, 0), sticky="nsew", width=48, height=48)
    st.layout("Card.TFrame", [("Card.bg", {"sticky": "nsew"})])
    st.configure("Card.TFrame", background=BG)
    inner = rounded(40, 40, 10, SURFACE, BORDER, edge=(12, 12), grow=(900, 640))
    st.element_create("Panel.bg", "image", inner, border=(12, 12), padding=(0, 0), sticky="nsew", width=40, height=40)
    st.layout("TLabelframe", [("Panel.bg", {"sticky": "nsew"})])
    st.configure("TLabelframe", background=SURFACE, labeloutside=True, labelmargins=(2, 0, 0, 6), padding=(12, 10, 12, 10))
    st.configure("TLabelframe.Label", background=SURFACE, foreground=INK, font=FONTS["bold"])
    st.layout("Panel.TFrame", [("Panel.bg", {"sticky": "nsew"})])
    st.configure("Panel.TFrame", background=SURFACE)
    st.layout("Card.TLabelframe", [("Card.bg", {"sticky": "nsew"})])
    st.configure("Card.TLabelframe", background=BG, labeloutside=False, labelmargins=(16, 12, 16, 2),
                 padding=(16, 6, 16, 14))
    st.configure("Card.TLabelframe.Label", background=SURFACE, foreground=INK, font=FONTS["head"])
    # the steps' page area
    st.element_create("Client.bg", "image", card, border=(16, 16), padding=(10, 10), sticky="nsew", width=48,
                      height=48)
    st.layout("Step.TNotebook", [("Client.bg", {"sticky": "nsew", "children": [("Notebook.client", {"sticky": "nsew"})]})])
    st.configure("Step.TNotebook", background=BG, padding=(6, 6, 6, 8))

    # progress bar
    tr = rounded(40, 12, 6, "#e7ebf3", edge=(7, 0), grow=(900, 12))
    bar = rounded(40, 12, 6, ACCENT, edge=(7, 0), grow=(900, 12))
    st.element_create("Horizontal.Progressbar.trough", "image", tr, border=(7, 0), padding=(0, 0), sticky="ew",
                      width=40, height=12)
    st.element_create("Horizontal.Progressbar.pbar", "image", bar, border=(7, 0), sticky="ew", width=40, height=12)
    st.layout("Horizontal.TProgressbar", [("Horizontal.Progressbar.trough", {"sticky": "nsew", "children": [
        ("Horizontal.Progressbar.pbar", {"side": "left", "sticky": "ns"})]})])
    st.configure("Horizontal.TProgressbar", thickness=12, background=SURFACE)


# ------------------------------------------------------------- widgets --
class Header(tk.Canvas):
    """Gradient title bar: title, subtitle and status pills (drawn, not widgets)."""

    def __init__(self, master, title: str, height: int = 58):
        super().__init__(master, height=height, highlightthickness=0, bd=0, bg=ACCENT)
        self.title, self.sub = title, ""
        self.pills: list = []             # (text, dot colour or None, style) ; style: "pill" | "badge"
        self.reserve = 0                  # px kept free on the right (buttons placed there)
        self.bind("<Configure>", lambda e: self.redraw())

    def set(self, sub: str, pills: list) -> None:
        if (sub, pills) != (self.sub, self.pills):
            self.sub, self.pills = sub, list(pills)
            self.redraw()

    def redraw(self) -> None:
        self.delete("all")
        w, h = max(self.winfo_width(), 200), int(self.cget("height"))
        steps = 64
        for i in range(steps):                       # horizontal gradient
            x0, x1 = w * i / steps, w * (i + 1) / steps + 1
            self.create_rectangle(x0, 0, x1, h, outline="", fill=mix(ACCENT, ACCENT_2, i / (steps - 1)))
        # logo: a ring on a rounded square
        self.create_oval(20, h / 2 - 15, 50, h / 2 + 15, fill=mix(ACCENT, "#ffffff", 0.22), outline="")
        self.create_oval(27, h / 2 - 8, 43, h / 2 + 8, outline="#ffffff", width=2.4)
        self.create_oval(32.5, h / 2 + 5, 37.5, h / 2 + 10, fill="#ffffff", outline="")
        self.create_text(64, h / 2 - (8 if self.sub else 0), text=self.title, anchor="w", fill="#ffffff",
                         font=FONTS.get("title", ("TkDefaultFont", 14, "bold")))
        if self.sub:
            self.create_text(64, h / 2 + 12, text=self.sub, anchor="w", fill=mix("#ffffff", ACCENT, 0.18),
                             font=FONTS.get("small", ("TkDefaultFont", 9)))
        x = w - 18 - self.reserve
        f = FONTS.get("small", ("TkDefaultFont", 9))
        fb = (f[0], f[1], "bold")
        for text, dot, style in reversed(self.pills):
            tid = self.create_text(0, 0, text=text, font=fb if style == "badge" else f, anchor="w")
            bx0, by0, bx1, by1 = self.bbox(tid)
            tw = bx1 - bx0
            pw = tw + (34 if dot else 22)
            x0 = x - pw
            fill = "#ffffff" if style == "badge" else mix(ACCENT_2 if x > w * 0.6 else ACCENT, "#ffffff", 0.2)
            self._pill(x0, h / 2 - 13, x, h / 2 + 13, fill)
            tx = x0 + (26 if dot else 11)
            self.coords(tid, tx, h / 2)
            self.itemconfigure(tid, fill=ACCENT_DARK if style == "badge" else "#ffffff")
            self.tag_raise(tid)
            if dot:
                self.create_oval(x0 + 11, h / 2 - 5, x0 + 21, h / 2 + 5, fill=dot, outline="#ffffff", width=1.5)
            x = x0 - 8

    def _pill(self, x0, y0, x1, y1, fill) -> None:
        r = (y1 - y0) / 2
        self.create_oval(x0, y0, x0 + 2 * r, y1, fill=fill, outline="")
        self.create_oval(x1 - 2 * r, y0, x1, y1, fill=fill, outline="")
        self.create_rectangle(x0 + r, y0, x1 - r, y1, fill=fill, outline="")


class Stepper(tk.Canvas):
    """Numbered circles joined by a line, one per step; the active one is highlighted (and the highlight slides
    over when the step changes). Done steps get a green tick. Click a step to open it."""

    def __init__(self, master, labels: list, on_select, height: int = 64):
        super().__init__(master, height=height, highlightthickness=0, bd=0, bg=BG)
        self.labels, self.on_select = labels, on_select
        self.done = [False] * len(labels)
        self.active = 0
        self._pos = 0.0                  # animated position of the highlight
        self._anim = None
        self.bind("<Configure>", lambda e: self.redraw())
        self.bind("<Button-1>", self._click)
        self.bind("<Motion>", self._hover)
        self._hot = None

    def _x(self, i: float) -> float:
        w = max(self.winfo_width(), 200)
        m = w / (2 * len(self.labels))
        return m + i * (w - 2 * m) / max(len(self.labels) - 1, 1)

    def set(self, active: int, done: list) -> None:
        changed = done != self.done
        self.done = list(done)
        if active != self.active:
            self.active = active
            self._animate()
        elif changed:
            self.redraw()

    def _animate(self) -> None:
        if self._anim is not None:
            self.after_cancel(self._anim)
        start, end, t0 = self._pos, float(self.active), time.monotonic()

        def step():
            t = min((time.monotonic() - t0) / 0.22, 1.0)
            e = 1 - (1 - t) ** 3                          # ease out
            self._pos = start + (end - start) * e
            self.redraw()
            self._anim = self.after(15, step) if t < 1 else None
        step()

    def redraw(self) -> None:
        self.delete("all")
        h = int(self.cget("height"))
        cy = 22
        n = len(self.labels)
        self.create_line(self._x(0), cy, self._x(n - 1), cy, fill=BORDER_STRONG, width=3, capstyle="round")
        done_to = max([i for i, d in enumerate(self.done) if d], default=-1)
        if done_to > 0:
            self.create_line(self._x(0), cy, self._x(done_to), cy, fill=mix(GREEN, "#ffffff", 0.35), width=3,
                             capstyle="round")
        # sliding highlight behind the active step
        px = self._x(self._pos)
        self.create_oval(px - 21, cy - 21, px + 21, cy + 21, fill=mix(ACCENT, BG, 0.78), outline="")
        f = FONTS.get("step", ("TkDefaultFont", 10, "bold"))
        fs = FONTS.get("small", ("TkDefaultFont", 9))
        for i, lab in enumerate(self.labels):
            x = self._x(i)
            act, dn = i == self.active, self.done[i]
            r = 15
            if act:
                self.create_oval(x - r, cy - r, x + r, cy + r, fill=ACCENT, outline="")
                txt, col = ("✓" if dn else str(i + 1)), "#ffffff"
            elif dn:
                self.create_oval(x - r, cy - r, x + r, cy + r, fill=GREEN, outline="")
                txt, col = "✓", "#ffffff"
            else:
                self.create_oval(x - r, cy - r, x + r, cy + r, fill=SURFACE,
                                 outline=ACCENT if self._hot == i else BORDER_STRONG, width=2)
                txt, col = str(i + 1), MUTED
            self.create_text(x, cy, text=txt, fill=col, font=f)
            self.create_text(x, cy + 30, text=lab, fill=INK if act else MUTED,
                             font=(fs[0], fs[1], "bold") if act else fs)

    def _index_at(self, x: float, y: float) -> Optional[int]:
        for i in range(len(self.labels)):
            if abs(x - self._x(i)) < 50 and y < 62:
                return i
        return None

    def _click(self, ev) -> None:
        i = self._index_at(ev.x, ev.y)
        if i is not None:
            self.on_select(i)

    def _hover(self, ev) -> None:
        i = self._index_at(ev.x, ev.y)
        self.configure(cursor="hand2" if i is not None else "")
        if i != self._hot:
            self._hot = i
            self.redraw()


def dot(master, size: int = 12, bg: str = SURFACE) -> tk.Canvas:
    """A status dot (Canvas with one oval tagged 'led')."""
    c = tk.Canvas(master, width=size + 4, height=size + 4, highlightthickness=0, bd=0, bg=bg)
    c.create_oval(2, 2, size + 2, size + 2, fill=FAINT, outline="", tags="led")
    return c



class ScrollPage(ttk.Frame):
    """A page whose content (self.inner) scrolls vertically when it is taller than the space it gets; when it
    is shorter, the content is stretched to the full height (so rows with weight still grow). The scroll bar
    only shows when needed. The mouse wheel scrolls it, except over lists and text that scroll themselves."""

    def __init__(self, master, padding=(18, 14, 18, 12)):
        super().__init__(master)
        self.columnconfigure(0, weight=1)
        self.rowconfigure(0, weight=1)
        self.canvas = tk.Canvas(self, bg=SURFACE, highlightthickness=0, bd=0, width=10, height=10)
        self.canvas.grid(row=0, column=0, sticky="nsew")
        self.bar = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.canvas.configure(yscrollcommand=self._set_bar)
        self.inner = ttk.Frame(self.canvas, padding=padding)
        self._win = self.canvas.create_window(0, 0, window=self.inner, anchor="nw")
        self.inner.bind("<Configure>", lambda e: self._fit())
        self.canvas.bind("<Configure>", lambda e: self._fit())
        self.canvas.bind("<Enter>", lambda e: self._wheel(True))
        self.canvas.bind("<Leave>", lambda e: self._wheel(False))
        self._shown = False

    def _fit(self) -> None:
        rw = self.inner.winfo_reqwidth()
        if int(self.canvas.cget("width")) != rw:          # ask for the content's width (scrolls only vertically)
            self.canvas.configure(width=rw)
        cw, ch = self.canvas.winfo_width(), self.canvas.winfo_height()
        need = self.inner.winfo_reqheight()
        self.canvas.itemconfigure(self._win, width=cw, height=max(need, ch))
        self.canvas.configure(scrollregion=(0, 0, cw, max(need, ch)))

    def _set_bar(self, lo, hi) -> None:
        show = float(lo) > 0.0 or float(hi) < 1.0
        if show != self._shown:
            self._shown = show
            if show:
                self.bar.grid(row=0, column=1, sticky="ns")
            else:
                self.bar.grid_remove()
        self.bar.set(lo, hi)

    def _wheel(self, on: bool) -> None:
        if on:
            self.canvas.bind_all("<MouseWheel>", self._on_wheel)
            self.canvas.bind_all("<Button-4>", self._on_wheel)
            self.canvas.bind_all("<Button-5>", self._on_wheel)
        else:
            for ev in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
                self.canvas.unbind_all(ev)

    def _on_wheel(self, ev) -> None:
        w = ev.widget
        try:
            if isinstance(w, (tk.Text, ttk.Treeview, tk.Listbox)) or w.winfo_class() in ("Treeview", "Text", "Listbox"):
                return
        except (AttributeError, tk.TclError):
            pass
        if not self._shown:
            return
        step = -1 if (getattr(ev, "num", 0) == 4 or getattr(ev, "delta", 0) > 0) else 1
        self.canvas.yview_scroll(step * 2, "units")
