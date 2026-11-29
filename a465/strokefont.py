"""A single-stroke font for writing with a marker, and a renderer to check it by eye.

Pure software. Each glyph is a list of strokes; a stroke is a polyline of (x, y) points in glyph units: the cap height
is 1.0, y runs from 0 (the baseline) up to 1.0 (a comma goes down to about -0.17), and x runs from 0 to the glyph's
advance width. The shapes are plain engineering-drawing letters: straight strokes where the letter is straight and
curves as polylines of 6 to 12 segments. Where a letter can be drawn in one stroke by going back over a short piece of
it (B, E, F, R, Y and so on), it is, so the pen lifts less. The zero has a slash through it, so it differs from O.

  * layout(text, height_mm, spacing): the strokes of a whole string in millimetres in a text frame (x along the
    writing direction from 0, y up from the baseline) and the total width.
  * render_png(strokes, path) and render_specimen(path): pictures for a visual check (Pillow).
"""
import math

CHARSET = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789 .,-+/:!?"
SPACE_ADVANCE = 0.4


def _arc(cx, cy, rx, ry, a0, a1, n):
    """n segments of an ellipse arc about (cx, cy), from angle a0 to a1 degrees (counter-clockwise is increasing);
    n + 1 points."""
    return [(cx + rx * math.cos(math.radians(a0 + (a1 - a0) * i / n)),
             cy + ry * math.sin(math.radians(a0 + (a1 - a0) * i / n))) for i in range(n + 1)]


def _rot180(strokes, width, height=1.0):
    return [[(width - x, height - y) for x, y in s] for s in strokes]


def _build():
    g = {}

    def add(ch, width, *strokes):
        g[ch] = (width, [list(s) for s in strokes])

    add("A", 0.7, [(0, 0), (0.35, 1), (0.7, 0), (0.5775, 0.35), (0.1225, 0.35)])
    add("B", 0.6, [(0, 0), (0, 1), (0.33, 1)] + _arc(0.33, 0.76, 0.25, 0.24, 90, -90, 8)[1:]
        + [(0, 0.52), (0.35, 0.52)] + _arc(0.35, 0.26, 0.25, 0.26, 90, -90, 8)[1:] + [(0, 0)])
    add("C", 0.6, _arc(0.3, 0.5, 0.3, 0.5, 45, 315, 10))
    add("D", 0.6, [(0, 0), (0, 1), (0.25, 1)] + _arc(0.25, 0.5, 0.35, 0.5, 90, -90, 8)[1:] + [(0, 0)])
    add("E", 0.5, [(0.5, 1), (0, 1), (0, 0.5), (0.4, 0.5), (0, 0.5), (0, 0), (0.5, 0)])
    add("F", 0.5, [(0.5, 1), (0, 1), (0, 0.5), (0.4, 0.5), (0, 0.5), (0, 0)])
    add("G", 0.6, _arc(0.3, 0.5, 0.3, 0.5, 45, 360, 11) + [(0.35, 0.5)])
    add("H", 0.6, [(0, 1), (0, 0), (0, 0.5), (0.6, 0.5), (0.6, 1), (0.6, 0)])
    add("I", 0.2, [(0.1, 0), (0.1, 1)])
    add("J", 0.45, [(0.45, 1), (0.45, 0.3)] + _arc(0.225, 0.3, 0.225, 0.3, 0, -180, 6)[1:])
    add("K", 0.55, [(0, 1), (0, 0)], [(0.55, 1), (0, 0.4), (0.55, 0)])
    add("L", 0.5, [(0, 1), (0, 0), (0.5, 0)])
    add("M", 0.75, [(0, 0), (0, 1), (0.375, 0.4), (0.75, 1), (0.75, 0)])
    add("N", 0.6, [(0, 0), (0, 1), (0.6, 0), (0.6, 1)])
    add("O", 0.65, _arc(0.325, 0.5, 0.325, 0.5, 90, 450, 12))
    add("P", 0.55, [(0, 0), (0, 1), (0.3, 1)] + _arc(0.3, 0.74, 0.25, 0.26, 90, -90, 8)[1:] + [(0, 0.48)])
    add("Q", 0.65, _arc(0.325, 0.5, 0.325, 0.5, 90, 450, 12), [(0.4, 0.25), (0.65, -0.05)])
    add("R", 0.6, [(0, 0), (0, 1), (0.3, 1)] + _arc(0.3, 0.74, 0.25, 0.26, 90, -90, 8)[1:]
        + [(0, 0.48), (0.3, 0.48), (0.6, 0)])
    add("S", 0.55, _arc(0.275, 0.76, 0.275, 0.24, 25, 270, 7) + _arc(0.275, 0.26, 0.275, 0.26, 90, -155, 7)[1:])
    add("T", 0.6, [(0, 1), (0.6, 1), (0.3, 1), (0.3, 0)])
    add("U", 0.6, [(0, 1), (0, 0.3)] + _arc(0.3, 0.3, 0.3, 0.3, 180, 360, 6)[1:] + [(0.6, 1)])
    add("V", 0.6, [(0, 1), (0.3, 0), (0.6, 1)])
    add("W", 0.9, [(0, 1), (0.2, 0), (0.45, 0.7), (0.7, 0), (0.9, 1)])
    add("X", 0.6, [(0, 0), (0.6, 1)], [(0.6, 0), (0, 1)])
    add("Y", 0.6, [(0, 1), (0.3, 0.5), (0.3, 0), (0.3, 0.5), (0.6, 1)])
    add("Z", 0.55, [(0, 1), (0.55, 1), (0, 0), (0.55, 0)])

    # slashed zero: the ellipse from the lower left going round once, then the slash up to the upper right
    cx, cy, rx, ry = 0.275, 0.5, 0.275, 0.5
    lo = (cx + rx * math.cos(math.radians(225)), cy + ry * math.sin(math.radians(225)))
    hi = (cx + rx * math.cos(math.radians(45)), cy + ry * math.sin(math.radians(45)))
    add("0", 0.55, _arc(cx, cy, rx, ry, 225, 585, 12) + [hi])
    add("1", 0.4, [(0, 0.78), (0.28, 1), (0.28, 0)])
    add("2", 0.55, _arc(0.275, 0.73, 0.275, 0.27, 160, -35, 6) + [(0, 0), (0.55, 0)])
    add("3", 0.55, _arc(0.27, 0.76, 0.26, 0.24, 150, -90, 7) + _arc(0.27, 0.26, 0.28, 0.26, 90, -150, 8)[1:])
    add("4", 0.6, [(0.42, 0), (0.42, 1), (0, 0.3), (0.6, 0.3)])
    add("5", 0.55, [(0.5, 1), (0.06, 1), (0.04, 0.55)] + _arc(0.26, 0.32, 0.29, 0.32, 135, -140, 9))
    six = [(0.48, 0.93), (0.3, 1), (0.14, 0.85), (0.04, 0.6)] + _arc(0.275, 0.3, 0.275, 0.3, 180, 540, 12)
    add("6", 0.55, six)
    add("7", 0.55, [(0, 1), (0.55, 1), (0.2, 0)])
    add("8", 0.55, _arc(0.275, 0.76, 0.235, 0.24, -90, 270, 10) + _arc(0.275, 0.26, 0.275, 0.26, 90, -270, 12))
    g["9"] = (0.55, _rot180(g["6"][1], 0.55))

    add(" ", SPACE_ADVANCE)
    add(".", 0.1, [(0.05, 0), (0.05, 0.07)])
    add(",", 0.12, [(0.08, 0.08), (0.08, 0), (0.01, -0.17)])
    add("-", 0.4, [(0, 0.5), (0.4, 0.5)])
    add("+", 0.4, [(0, 0.5), (0.4, 0.5)], [(0.2, 0.7), (0.2, 0.3)])
    add("/", 0.4, [(0, 0), (0.4, 1)])
    add(":", 0.1, [(0.05, 0.55), (0.05, 0.62)], [(0.05, 0), (0.05, 0.07)])
    add("!", 0.1, [(0.05, 1), (0.05, 0.3)], [(0.05, 0), (0.05, 0.07)])
    add("?", 0.5, _arc(0.25, 0.73, 0.25, 0.27, 160, -40, 7) + [(0.25, 0.4), (0.25, 0.3)], [(0.25, 0), (0.25, 0.07)])
    return g


GLYPHS = _build()


def glyph(ch):
    """(advance, strokes) of one character in glyph units. Lower case is the upper case glyph. ValueError for a
    character that is not in CHARSET."""
    key = ch.upper() if len(ch) == 1 else ch
    if key not in GLYPHS:
        raise ValueError(f"no glyph for the character {ch!r}")
    return GLYPHS[key]


def layout(text, height_mm, spacing=0.25):
    """(strokes, width_mm) for `text`: strokes are polylines of (x, y) in mm in a text frame with x along the writing
    direction from 0 and y up from the baseline (cap height = height_mm), `spacing` times the height between
    glyphs. The width runs from 0 to the right edge of the last glyph. ValueError for an unknown character."""
    if height_mm <= 0:
        raise ValueError("height must be above 0")
    if not text:
        raise ValueError("no text")
    strokes, x = [], 0.0
    for n, ch in enumerate(text):
        adv, gs = glyph(ch)
        if n:
            x += spacing * height_mm
        for s in gs:
            strokes.append([(x + px * height_mm, py * height_mm) for px, py in s])
        x += adv * height_mm
    return strokes, x


# ---------------------------------------------------------------------------------- pictures

def render_png(strokes, path, px_per_mm=10.0, margin_mm=6.0, grid_mm=10.0, line_mm=1.2, width_mm=None, height_mm=None):
    """Write the strokes (polylines in mm, y up) to a PNG: white background, a light grid every grid_mm, dark strokes
    with round joins. The picture covers the strokes' bounding box plus the margin (or at least width_mm by height_mm
    from the origin when given)."""
    from PIL import Image, ImageDraw
    pts = [p for s in strokes for p in s]
    x0 = min([p[0] for p in pts] + [0.0]) - margin_mm
    y0 = min([p[1] for p in pts] + [0.0]) - margin_mm
    x1 = max([p[0] for p in pts] + [width_mm or 0.0]) + margin_mm
    y1 = max([p[1] for p in pts] + [height_mm or 0.0]) + margin_mm
    w, h = int(math.ceil((x1 - x0) * px_per_mm)), int(math.ceil((y1 - y0) * px_per_mm))
    img = Image.new("RGB", (w, h), "white")
    d = ImageDraw.Draw(img)

    def px(p):
        return ((p[0] - x0) * px_per_mm, (y1 - p[1]) * px_per_mm)

    g = math.ceil(x0 / grid_mm) * grid_mm
    while g <= x1:
        d.line([px((g, y0)), px((g, y1))], fill=(222, 222, 222), width=1)
        g += grid_mm
    g = math.ceil(y0 / grid_mm) * grid_mm
    while g <= y1:
        d.line([px((x0, g)), px((x1, g))], fill=(222, 222, 222), width=1)
        g += grid_mm
    wpx = max(1, int(round(line_mm * px_per_mm)))
    r = wpx / 2.0
    for s in strokes:
        xy = [px(p) for p in s]
        d.line(xy, fill=(20, 20, 40), width=wpx)
        for cx, cy in xy:
            d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(20, 20, 40))
    img.save(path)
    return path


def specimen_strokes(height_mm=25.0, per_row=11):
    """The whole character set in rows of per_row characters, as strokes in mm (the top row has the highest y)."""
    chars = [c for c in CHARSET if c != " "]
    rows = [chars[i:i + per_row] for i in range(0, len(chars), per_row)]
    pitch = height_mm * 1.6
    out = []
    for r, row in enumerate(rows):
        strokes, _ = layout("".join(row), height_mm, spacing=0.6)
        dy = (len(rows) - 1 - r) * pitch
        out += [[(x, y + dy) for x, y in s] for s in strokes]
    return out


def render_specimen(path, height_mm=25.0, px_per_mm=8.0):
    """Write a sheet with every character of CHARSET (space has no strokes) to a PNG."""
    return render_png(specimen_strokes(height_mm), path, px_per_mm=px_per_mm, margin_mm=8.0)
