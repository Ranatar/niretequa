"""rev. 0.9c: debossed reliefs on printed parts.

* part numbers: the part's running number, debossed 0.6 mm into its top face (in print orientation) or, if the top
  has no room, into the face on the bed (mirrored, so it reads from below); at least 1.2 mm of solid stays under the
  text; text 3..6 mm high (rev. 0.18e: straight strokes as on the postal index, seg_text; were PT Sans Bold); a part
  with no flat room for 3.5 mm digits gets no number;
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
FLOOR = 1.2            # solid left under the text
MARGIN = 0.8           # text to the face's edge
HEIGHTS = (6.0, 5.0, 4.0, 3.5, 3.0)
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
        'MV1': ('TL', 'BC'), 'MV2': ('TR', 'BC')}
SEG_CHARS = {'0': ('T', 'B', 'LU', 'LL', 'RU', 'RL'), '1': ('DU', 'RU', 'RL'), '2': ('T', 'RU', 'DL', 'B'),
             '3': ('T', 'DU', 'M', 'RL', 'B'), '4': ('LU', 'M', 'RU', 'RL'), '5': ('T', 'LU', 'M', 'RL', 'B'),
             '6': ('DU', 'LL', 'M', 'RL', 'B'), '7': ('T', 'DU', 'LL'), '8': ('T', 'M', 'B', 'LU', 'LL', 'RU', 'RL'),
             '9': ('T', 'LU', 'RU', 'M', 'DL'), 'M': ('LU', 'LL', 'RU', 'RL', 'MV1', 'MV2'), 'М': ('LU', 'LL', 'RU', 'RL', 'MV1', 'MV2')}


def seg_text(text, height=5.0):
    """The string in straight strokes (SEG_CHARS), y up, origin at the left of the baseline, `height` the digits'
    height -- as text_geom gives it. Characters it has no strokes for are left out."""
    from shapely.geometry import LineString
    w = SEG_W * height
    sw = max(SEG_STROKE[0], SEG_STROKE[1] * height)
    e = sw / 2
    out, x = [], 0.0
    for ch in text:
        segs = SEG_CHARS.get(ch)
        if segs is None:
            continue
        P_ = {'TL': (x + e, height - e), 'TR': (x + w - e, height - e), 'ML': (x + e, height / 2), 'MR': (x + w - e, height / 2),
              'BL': (x + e, e), 'BR': (x + w - e, e), 'BC': (x + w / 2, height / 2)}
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


def _place(region, text_by_h):
    """Find a place for the text inside region (shapely); returns the placed geometry or None."""
    if region is None or region.is_empty:
        return None
    from shapely.ops import polylabel
    pr = prep(region)
    parts = list(region.geoms) if isinstance(region, MultiPolygon) else [region]
    parts = sorted(parts, key=lambda p: -p.area)[:4]
    for h in HEIGHTS:
        t = text_by_h(h)
        for rot in (0, 90):
            tg = affinity.rotate(t, rot, origin=(0, 0))
            b = tg.bounds; w, hh = b[2] - b[0], b[3] - b[1]
            for p in parts:
                if p.area < w * hh:
                    continue
                c = polylabel(p, 0.2)
                cands = [(c.x, c.y)]
                pb = p.bounds
                for gx in np.arange(pb[0] + w / 2, pb[2] - w / 2 + 1e-6, 1.0):
                    for gy in np.arange(pb[1] + hh / 2, pb[3] - hh / 2 + 1e-6, 1.0):
                        cands.append((gx, gy))
                cands.sort(key=lambda q: (q[0] - c.x) ** 2 + (q[1] - c.y) ** 2)
                for cx, cy in cands[:400]:
                    pl = affinity.translate(tg, cx - (b[0] + b[2]) / 2, cy - (b[1] + b[3]) / 2)
                    if pr.contains(pl.envelope.buffer(0.2)) or pr.contains(pl.buffer(0.3)):
                        return pl
    return None


# rev. 0.16a: where a number goes is remembered between builds (fcache, gen/model_cache/numbers.pkl): the key is the
# part's exact mesh in print orientation and the number; the fingerprint -- this code, the glyph code and the font; the
# value is the decision of number_part (the face and the placed outline, or none). A part that has not changed gets its
# number cut where it went before without the search (the search was 40 % of a build); a changed part, a new number or
# changed code is searched anew. build.py drops the values it did not ask for (numbers_prune).
def _num_store():
    import fcache
    here = os.path.dirname(os.path.abspath(__file__))
    return fcache.store(os.path.join(CACHE, 'numbers.pkl'),
                        fcache.fingerprint([__file__, os.path.join(here, '..', 'font', 'glyphgeom.py'), SANS], extra=f'{DEPTH} {FLOOR} {MARGIN} {HEIGHTS}'))


def numbers_prune():
    _num_store().prune()


def _num_key(mesh, n, bottom_only):
    import hashlib
    V, F = geo.to_arrays(mesh)
    h = hashlib.md5(np.ascontiguousarray(V, np.float64).tobytes())
    h.update(np.ascontiguousarray(F, np.int64).tobytes())
    h.update(f'{n}|{bool(bottom_only)}'.encode())
    return h.hexdigest()


def number_part(mesh, n, bottom_only=False):
    """As _number_part, but a number that would split the part (a thin bridge cut through) is dropped."""
    key, st = _num_key(mesh, n, bottom_only), _num_store()
    hit = st.get(key)
    if hit is not None:
        where, wkb = hit
        if where is None:
            return mesh, None
        from shapely import wkb as WKB
        return _num_apply(mesh, where, WKB.loads(wkb)), where
    m2, where, pl = _number_part(mesh, n, bottom_only)
    if where is not None and len(m2.decompose()) != len(mesh.decompose()):
        m2, where, pl = mesh, None, None
    st.put(key, (where, None if pl is None else pl.wkb))
    return m2, where


def _num_apply(mesh, where, pl):
    lo, hi = np.array(mesh.bounding_box()).reshape(2, 3)
    if where == 'top':
        return cut_top(mesh, pl, hi[2])
    cs = geo.shapely_to_cs(pl)
    return mesh - cs.extrude(DEPTH + 1.0).translate((0, 0, lo[2] - 1.0))


def _number_part(mesh, n, bottom_only=False):
    """Deboss the number n into a part already in print orientation (on the bed, z >= 0).
    Returns (mesh, where, outline) with where in ('top', 'bottom', None)."""
    label = str(n)
    lo, hi = np.array(mesh.bounding_box()).reshape(2, 3)
    ztop, zbot = hi[2], lo[2]
    if ztop - zbot < DEPTH + FLOOR + 0.2:
        return mesh, None, None
    def region(z_face, z_floor):
        a = _slice(mesh, z_face); b = _slice(mesh, z_floor)
        if a is None or b is None:
            return None
        r = a.intersection(b).buffer(-MARGIN)
        return None if r.is_empty else r
    # top face
    r = None if bottom_only else region(ztop - 0.05, ztop - DEPTH - FLOOR)
    pl = _place(r, lambda h: seg_text(label, h)) if r is not None else None
    if pl is not None:
        return _num_apply(mesh, 'top', pl), 'top', pl
    # the face on the bed: the text is mirrored so it reads from below
    r = region(zbot + 0.05, zbot + DEPTH + FLOOR)
    pl = _place(r, lambda h: affinity.scale(seg_text(label, h), -1, 1, origin=(0, 0)))
    if pl is not None:
        return _num_apply(mesh, 'bottom', pl), 'bottom', pl
    return mesh, None, None


def number_rear(mesh, n, height=3.0):
    """rev. 0.14: the running number of a key cap debossed into its rear face (toward the machine, hidden from the
    typist), read from behind; the top keeps only the legend. Works on the cap in model coordinates."""
    lo, hi = np.array(mesh.bounding_box()).reshape(2, 3)
    y1 = hi[1]
    # the cap block: the top 8 mm (the stem below is narrower and is not on this face)
    z1 = hi[2]; z0 = z1 - 8.0
    h = min(height, (z1 - z0) - 2 * MARGIN - 0.6)
    g = seg_text(str(n), h)
    if g is None:
        return mesh, None
    b = g.bounds
    g = affinity.translate(g, -(b[0] + b[2]) / 2, -(b[1] + b[3]) / 2)
    g = affinity.scale(g, -1, 1, origin=(0, 0))             # read from behind: the reader's right is -x
    xc = (lo[0] + hi[0]) / 2; zc = (z0 + z1) / 2
    cut = geo.shapely_to_cs(g).extrude(DEPTH + 1.0).transform(np.array([[1, 0, 0, xc], [0, 0, -1, y1 + 1.0], [0, 1, 0, zc]], float))
    return mesh - cut, 'rear'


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
