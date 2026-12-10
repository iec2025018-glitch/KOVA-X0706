"""Tiny A4 document builder on matplotlib (no reportlab available without pip).

Elements: H1/H2/H3, paragraphs with **bold** runs, bullets, tables (wrapped
cells, header repeated across pages), callout boxes, figures, page breaks.
Coordinates are points: one axes covers the page, 0..595 x 0..842.
"""
import re
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.backends.backend_agg import RendererAgg
from matplotlib.font_manager import FontProperties
from matplotlib.patches import Rectangle

plt.rcParams["text.usetex"] = False
plt.rcParams["text.parse_math"] = False
plt.rcParams["pdf.fonttype"] = 42

W, H = 595.0, 842.0
ML, MR, MT, MB = 56.0, 56.0, 58.0, 54.0
CW = W - ML - MR
INK, MUTED, ACCENT, RULE = "#1f2328", "#57606a", "#2f5d8a", "#d0d7de"
HEAD_FILL, ZEBRA, BOX_FILL = "#e9eff5", "#f6f8fa", "#f3f6f9"
FAMILY = "DejaVu Sans"

_R = RendererAgg(W, H, 72)
_cache = {}


def fp(size, bold=False, italic=False):
    return FontProperties(family=FAMILY, size=size,
                          weight="bold" if bold else "normal",
                          style="italic" if italic else "normal")


def tw(s, size, bold=False):
    k = (s, size, bold)
    if k not in _cache:
        _cache[k] = _R.get_text_width_height_descent(s, fp(size, bold), ismath=False)[0]
    return _cache[k]


def runs(text, bold=False):
    """'a **b**. c' -> words, each a list of (piece, bold); no space inside a word."""
    words, cur, b = [], [], bold
    for i, part in enumerate(re.split(r"\*\*", text)):
        pb = (not bold) if i % 2 else bold
        toks = re.split(r"(\s+)", part)
        for t in toks:
            if t == "":
                continue
            if t.isspace():
                if cur:
                    words.append(cur)
                    cur = []
            else:
                cur.append((t, pb))
    if cur:
        words.append(cur)
    return words


def wrap(text, size, width, bold=False):
    """Return lines; each line is [(x, piece, bold)]."""
    lines, cur, x = [], [], 0.0
    sp = tw(" ", size) or size * 0.3
    for word in runs(text, bold):
        ww = sum(tw(t, size, b) for t, b in word)
        if cur and x + ww > width:
            lines.append(cur)
            cur, x = [], 0.0
        for t, b in word:
            cur.append((x, t, b))
            x += tw(t, size, b)
        x += sp
    if cur:
        lines.append(cur)
    return lines or [[]]


class Doc:
    def __init__(self, path, title, subtitle=""):
        self.pdf = PdfPages(path)
        self.title, self.subtitle = title, subtitle
        self.page = 0
        self.fig = None
        self._new_page()

    # ---- page management -------------------------------------------------
    def _new_page(self):
        if self.fig is not None:
            self._finish_page()
        self.page += 1
        self.fig = plt.figure(figsize=(W / 72, H / 72))
        self.ax = self.fig.add_axes([0, 0, 1, 1])
        self.ax.set_xlim(0, W)
        self.ax.set_ylim(0, H)
        self.ax.axis("off")
        self.y = H - MT

    def _finish_page(self):
        a = self.ax
        a.plot([ML, W - MR], [H - 40, H - 40], color=RULE, lw=0.6)
        a.text(ML, H - 34, self.title, fontsize=7.5, color=MUTED, family=FAMILY)
        a.text(W - MR, 30, f"{self.page}", fontsize=7.5, color=MUTED,
               family=FAMILY, ha="right")
        if self.subtitle:
            a.text(ML, 30, self.subtitle, fontsize=7.5, color=MUTED, family=FAMILY)
        self.pdf.savefig(self.fig)
        plt.close(self.fig)

    def need(self, h):
        if self.y - h < MB:
            self._new_page()

    def close(self):
        self._finish_page()
        self.fig = None
        self.pdf.close()

    # ---- primitives --------------------------------------------------------
    def _draw_lines(self, lines, x0, size, lead, color=INK, italic=False):
        for ln in lines:
            self.y -= lead
            for x, w, b in ln:
                self.ax.text(x0 + x, self.y, w, fontsize=size, color=color,
                             fontproperties=fp(size, b, italic), va="baseline")

    def space(self, h):
        self.y -= h

    def pagebreak(self):
        self._new_page()

    def title_block(self, title, sub, meta):
        self.y -= 30
        for ln in wrap(title, 22, CW, True):
            self.y -= 27
            self.ax.text(ML, self.y, " ".join(w for _, w, _ in ln), fontsize=22,
                         color=INK, fontproperties=fp(22, True))
        self.y -= 8
        self._draw_lines(wrap(sub, 12, CW), ML, 12, 16, MUTED)
        self.y -= 6
        self._draw_lines(wrap(meta, 8.5, CW), ML, 8.5, 12, MUTED)
        self.y -= 10
        self.ax.plot([ML, W - MR], [self.y, self.y], color=ACCENT, lw=1.6)
        self.y -= 14

    def h2(self, text):
        self.need(60)
        self.y -= 14
        self._draw_lines(wrap(text, 14, CW, True), ML, 14, 18, ACCENT)
        self.y -= 5
        self.ax.plot([ML, W - MR], [self.y, self.y], color=RULE, lw=0.6)
        self.y -= 4

    def h3(self, text):
        self.need(110)
        self.y -= 8
        self._draw_lines(wrap(text, 11, CW, True), ML, 11, 14, INK)
        self.y -= 2

    def p(self, text, size=9.5, color=INK, indent=0.0, after=5.0, italic=False):
        lead = size * 1.42
        lines = wrap(text, size, CW - indent)
        for i in range(0, len(lines)):
            self.need(lead)
            self._draw_lines([lines[i]], ML + indent, size, lead, color, italic)
        self.y -= after

    def bullets(self, items, size=9.5, indent=12.0, after=5.0):
        lead = size * 1.42
        for it in items:
            lvl, text = (it if isinstance(it, tuple) else (0, it))
            ind = indent + lvl * 14
            lines = wrap(text, size, CW - ind - 10)
            for i, ln in enumerate(lines):
                self.need(lead)
                self.y -= lead
                if i == 0:
                    self.ax.text(ML + ind, self.y, "•" if lvl == 0 else "–",
                                 fontsize=size, color=ACCENT if lvl == 0 else MUTED,
                                 family=FAMILY)
                for x, w, b in ln:
                    self.ax.text(ML + ind + 10 + x, self.y, w, fontsize=size,
                                 color=INK, fontproperties=fp(size, b))
            self.y -= 1.5
        self.y -= after

    def callout(self, title, text, size=9.2):
        lead = size * 1.42
        lines = wrap(text, size, CW - 24)
        tl = wrap(title, size + 0.5, CW - 24, True)
        h = (len(lines) + len(tl)) * lead + 18
        self.need(h + 6)
        top = self.y - 4
        self.ax.add_patch(Rectangle((ML, top - h), CW, h, facecolor=BOX_FILL,
                                    edgecolor="none"))
        self.ax.add_patch(Rectangle((ML, top - h), 3, h, facecolor=ACCENT,
                                    edgecolor="none"))
        self.y = top - 6
        self._draw_lines(tl, ML + 14, size + 0.5, lead, INK)
        self._draw_lines(lines, ML + 14, size, lead, INK)
        self.y = top - h - 10

    def table(self, header, rows, widths, size=8.2, after=8.0, head_size=None):
        """widths: fractions of CW. Cells accept **bold**."""
        head_size = head_size or size
        lead = size * 1.36
        pad = 4.0
        colw = [f * CW for f in widths]
        xs = [ML]
        for c in colw[:-1]:
            xs.append(xs[-1] + c)

        def layout(row, sz, bold=False):
            cells = [wrap(str(c), sz, colw[i] - 2 * pad, bold) for i, c in enumerate(row)]
            n = max(len(c) for c in cells)
            return cells, n * sz * 1.36 + 2 * pad

        def draw_row(row, fill, bold=False, sz=size):
            cells, h = layout(row, sz, bold)
            if fill:
                self.ax.add_patch(Rectangle((ML, self.y - h), CW, h,
                                            facecolor=fill, edgecolor="none"))
            for i, lines in enumerate(cells):
                yy = self.y - pad
                for ln in lines:
                    yy -= sz * 1.36
                    for x, w, b in ln:
                        self.ax.text(xs[i] + pad + x, yy + sz * 0.28, w, fontsize=sz,
                                     color=INK, fontproperties=fp(sz, b))
            self.y -= h
            self.ax.plot([ML, W - MR], [self.y, self.y], color=RULE, lw=0.5)

        hh = layout(header, head_size, True)[1]
        first = layout(rows[0], size)[1] if rows else 0
        self.need(hh + first + 4)
        self.ax.plot([ML, W - MR], [self.y, self.y], color=ACCENT, lw=0.9)
        draw_row(header, HEAD_FILL, True, head_size)
        for k, r in enumerate(rows):
            h = layout(r, size)[1]
            if self.y - h < MB:
                self._new_page()
                self.ax.plot([ML, W - MR], [self.y, self.y], color=ACCENT, lw=0.9)
                draw_row(header, HEAD_FILL, True, head_size)
            draw_row(r, ZEBRA if k % 2 else None)
        self.y -= after

    def figure(self, height, draw, caption=None):
        """draw(fig, rect) with rect=[l,b,w,h] in figure fractions."""
        cap_lines = wrap(caption, 8.2, CW) if caption else []
        total = height + len(cap_lines) * 11.5 + 8
        self.need(total)
        b = self.y - height
        draw(self.fig, [ML / W, b / H, CW / W, height / H])
        self.y = b - 4
        if cap_lines:
            self._draw_lines(cap_lines, ML, 8.2, 11.5, MUTED)
        self.y -= 8
