"""rev. 0.9c: debossed reliefs on printed parts.

* part numbers: the digits' straight strokes (seg_text); where a number goes on a part is partnum.py's;
* key legends: the key's glyphs debossed into the cap top: the lower register large (lower left), the upper small
  (upper right); service keys get a symbol (DejaVu Sans Bold), the space bars "4u" / "6u".
Text outlines come from the fonts as shapely geometry; strokes of the tengwar are thickened to 0.8 mm at their size
(thicken.slug_geometry), so a 0.4 mm nozzle can form every groove."""
import os, pickle, math
import numpy as np
from fontTools.ttLib import TTFont
from shapely import affinity
from shapely.geometry import Polygon, MultiPolygon, box as sbox
from shapely.ops import unary_union
from shapely.prepared import prep
from manifold3d import Manifold, CrossSection, OpType
import params as P
import data as D
import geo
from glyphgeom import glyph_geom
from thicken import slug_geometry

FONTS = os.path.join(D.ROOT, 'fonts')
SANS = os.path.join(FONTS, 'PT_Sans-Web-Bold.ttf')
SYM = os.path.join(FONTS, 'DejaVuSans-Bold.ttf')
DEPTH = 0.6            # deboss depth
CACHE = os.path.join(D.ROOT, 'gen', 'model_cache')
_fonts = {}


def _font(path):
    if path not in _fonts:
        f = TTFont(path)
        _fonts[path] = (f.getGlyphSet(), f.getBestCmap(), f['head'].unitsPerEm, f)
    return _fonts[path]


def text_geom(text, path=SANS, height=5.0, cap=True):
    """Outline of a string, y up, origin at the left of the baseline; `height` is the height of the digits (cap
    height) or, with cap=False, of the em."""
    gs, cmap, upm, f = _font(path)
    x = 0.0; out = []
    for ch in text:
        name = cmap.get(ord(ch))
        if name is None:
            continue
        g = glyph_geom(gs, name)
        if g is not None and not g.is_empty:
            out.append(affinity.translate(g, x, 0))
        x += gs[name].width
    g = unary_union(out) if out else None
    if g is None:
        return None
    if cap:
        b = _font(path)[1].get(ord('0'))
        ref = glyph_geom(gs, b).bounds[3] if b else upm * 0.7
    else:
        ref = upm
    s = height / ref
    return affinity.scale(g, s, s, origin=(0, 0)).buffer(0)


# rev. 0.18e: numbers in straight strokes, as the digits of the postal index template: a box of two squares, its sides,
# its middle line and two diagonals (from the upper right corner to the middle of the left side, from the middle of the
# right side to the lower left corner). The outlines are a few straight edges: the PT Sans digits had hundreds of
# points on their curves, and the base's tiles, with a number by every hole, came to 4-8 MB of STL each.
SEG_W = 0.55            # the digit's width to its height
SEG_GAP = 0.32          # the space between digits to the height
SEG_STROKE = (0.8, 0.13)  # the stroke: at least 0.8 mm (two lines of a 0.4 mm nozzle), else this part of the height
_SEG = {'T': ('TL', 'TR'), 'M': ('ML', 'MR'), 'B': ('BL', 'BR'), 'LU': ('TL', 'ML'), 'LL': ('ML', 'BL'),
        'RU': ('TR', 'MR'), 'RL': ('MR', 'BR'), 'DU': ('TR', 'ML'), 'DL': ('MR', 'BL'),
        'MV1': ('TL', 'BC'), 'MV2': ('TR', 'BC'), 'AS': ('UC', 'DC'), 'AL': ('DC', 'LC'), 'AR': ('DC', 'RC')}
SEG_CHARS = {'0': ('T', 'B', 'LU', 'LL', 'RU', 'RL'), '1': ('DU', 'RU', 'RL'), '2': ('T', 'RU', 'DL', 'B'),
             '3': ('T', 'DU', 'M', 'RL', 'B'), '4': ('LU', 'M', 'RU', 'RL'), '5': ('T', 'LU', 'M', 'RL', 'B'),
             '6': ('DU', 'LL', 'M', 'RL', 'B'), '7': ('T', 'DU', 'LL'), '8': ('T', 'M', 'B', 'LU', 'LL', 'RU', 'RL'),
             '9': ('T', 'LU', 'RU', 'M', 'DL'), 'M': ('LU', 'LL', 'RU', 'RL', 'MV1', 'MV2'), 'М': ('LU', 'LL', 'RU', 'RL', 'MV1', 'MV2'), '-': ('M',),
             'v': ('AS', 'AL', 'AR')}          # rev. 0.25: an arrow, before the number of a neighbour (rev. 0.26: down, to the digits' foot)
SEG_NARROW = {'v': 0.5}                        # characters of another width, to the height


def seg_text(text, height=5.0, stroke=None):
    """The string in straight strokes (SEG_CHARS), y up, origin at the left of the baseline, `height` the digits'
    height -- as text_geom gives it. Characters it has no strokes for are left out."""
    from shapely.geometry import LineString
    w = SEG_W * height
    sw = stroke or max(SEG_STROKE[0], SEG_STROKE[1] * height)
    e = sw / 2
    out, x = [], 0.0
    for ch in text:
        segs = SEG_CHARS.get(ch)
        if segs is None:
            continue
        w = SEG_NARROW.get(ch, SEG_W) * height
        P_ = {'TL': (x + e, height - e), 'TR': (x + w - e, height - e), 'ML': (x + e, height / 2), 'MR': (x + w - e, height / 2),
              'BL': (x + e, e), 'BR': (x + w - e, e), 'BC': (x + w / 2, height / 2),
              'UC': (x + w / 2, height), 'DC': (x + w / 2, e * 1.2), 'LC': (x + e * 0.7, height * 0.42), 'RC': (x + w - e * 0.7, height * 0.42)}
        g = unary_union([LineString([P_[a_], P_[b_]]).buffer(e, cap_style=3, join_style=2) for a_, b_ in (_SEG[s_] for s_ in segs)])
        out.append(g.intersection(sbox(x, 0.0, x + w, height)))
        x += w + SEG_GAP * height
    return unary_union(out).buffer(0) if out else None


def tengwar_geom(item, em, pmin=0.8):
    """Glyphs of a keyboard item (as on the shuttle, not mirrored), y up, in mm at em size `em`, strokes >= pmin."""
    import fcache                          # rev. 0.16a: cached in the font's CACHE/kcaps.pkl (before: a file per item)
    here = os.path.dirname(os.path.abspath(__file__))
    st = fcache.store(os.path.join(D.CACHE, 'kcaps.pkl'),
                      D.glyph_fp(__file__, os.path.join(here, 'typeblocks.py'), os.path.join(here, '..', 'shuttle', 'layout.py')))
    key = f'{item}|{em:.2f}|{pmin}'
    if key in st:
        return st.get(key)
    import typeblocks as TB
    s = em / 1000.0
    gs = []
    for gname, x0, y0 in TB.item_glyphs(item):
        g = slug_geometry(D.GLYPHSET, gname, em, pmin)[0]
        gs.append(affinity.translate(affinity.scale(g, s, s, origin=(0, 0)), x0 * em / P.EM, y0 * em / P.EM))
    g = unary_union(gs).buffer(0) if gs else None
    st.put(key, g)
    return g


def fit_box(g, x0, y0, x1, y1, anchor='c', smax=1.0):
    """Scale g to fit the box (by at most smax) and place it at the anchor (c = centre, ll / ur = corners)."""
    b = g.bounds; w, h = b[2] - b[0], b[3] - b[1]
    s = min(smax, (x1 - x0) / max(w, 1e-6), (y1 - y0) / max(h, 1e-6))
    g = affinity.scale(g, s, s, origin=(b[0], b[1]))
    b = g.bounds; w, h = b[2] - b[0], b[3] - b[1]
    if anchor == 'll':
        tx, ty = x0, y0
    elif anchor == 'ur':
        tx, ty = x1 - w, y1 - h
    else:
        tx, ty = (x0 + x1 - w) / 2, (y0 + y1 - h) / 2
    return affinity.translate(g, tx - b[0], ty - b[1])


def cut_top(mesh, g, ztop, depth=DEPTH):
    """Deboss the 2D shape g (x, y in model coordinates) into the face at z = ztop."""
    if g is None or g.is_empty:
        return mesh
    cs = geo.shapely_to_cs(g)
    tool = cs.extrude(depth + 1.0).translate((0, 0, ztop - depth))
    return mesh - tool


def _slice(mesh, z):
    polys = mesh.slice(z).to_polygons()
    rings = [Polygon(p) for p in polys if len(p) >= 3]
    if not rings:
        return None
    # even-odd: outer rings and holes
    g = None
    for r in sorted(rings, key=lambda r: -abs(r.area)):
        r = r.buffer(0)
        g = r if g is None else g.symmetric_difference(r)
    return g


# ------------------------------------------------------------------ key legends
SERVICE = {'shift': '⇧', 'bksp': '⌫', 'back': '⟲', 'space4': '4u', 'space6': '6u'}


def _smax(item):
    """A lone tehta is a small glyph: on the cap it may grow up to 1.8 times to be seen and felt."""
    return 1.8 if isinstance(item, str) and item.startswith('mark:') else 1.0


def key_legend(k, top_z):
    """2D legend of key k (dict from parts.key_list) in model x, y, for the cap top at height top_z."""
    ps = key_legend_parts(k, top_z)
    gs = [g for g in ps.values() if g is not None]
    return unary_union(gs) if gs else None


def key_legend_parts(k, top_z):
    """rev. 0.14: the legend's pieces {'lo', 'up', 'svc'} (shapely, model x, y) -- the page paints exactly these."""
    w = k['w']; d = 14.0 if k['kind'] == 'space' else w
    x0, x1 = k['x'] - w / 2 + 1.6, k['x'] + w / 2 - 1.6
    y0, y1 = k['y'] - d / 2 + 1.6, k['y'] + d / 2 - 1.6
    out = dict(lo=None, up=None, svc=None)
    if k['kind'] == 'char':
        lo, up = D.ROWS[k['r']][k['c']]
        if lo is not None:
            g = tengwar_geom(lo, 9.0)
            if g is not None and not g.is_empty:
                out['lo'] = fit_box(g, x0, y0, x0 + 9.5, y0 + 9.5, 'll', _smax(lo))
        if up is not None:
            g = tengwar_geom(up, 5.5)
            if g is not None and not g.is_empty:
                out['up'] = fit_box(g, x1 - 5.5, y1 - 5.5, x1, y1, 'ur', _smax(up))
        return out
    sym = SERVICE.get(k['id'])
    if sym is None:
        return out
    if k['kind'] == 'space':
        g = text_geom(sym, SANS, 6.0)
    else:
        g = text_geom(sym, SYM, 11.0, cap=False)
    out['svc'] = fit_box(g, x0, y0, x1, y1, 'c') if g is not None else None
    return out
