"""rev. 0.15: the height of the tehtar, from the font.

The machine strikes every dead mark from its own type, always at the same height on the type block. Since 0.15 the
sheet can be let down before an above-mark is struck (heightblock.py, the H block), so the mark lands higher on the
sheet by k steps of HU = u/2 = 0.265 mm. This module says, for the font of the shuttle, by how much:

  * h (per advancing letter, 0..H_MAX): how much higher than over an ordinary letter the font puts a tehta over this
    one (silme, esse, halla in Alcarin). It is the fourth tab of the letter's cell on the comb (reader.py), read with
    W, B and C, and held by sector H.
  * k_bar (per font): how much higher a tehta goes over a bar above (the nasal bars). The bar key pushes sector H to
    at least k_bar (a second follower; the ratchet keeps the larger of the two), and the bar's own type is cast lower
    by k_bar, so the bar itself still lands where the font puts it.
  * dy (per above mark): the shift of the mark on its type so that over an ordinary letter it stands where the font
    puts it (fonts whose marks have their own anchor heights; Alcarin's are all at 400 and do not move).

Where they come from:
  * fonts with mark-to-base anchors (Alcarin and the CSUR fonts read by fontprof.raw): h from the letters' top anchors
    (top y minus the most common top y), k_bar from the font's own mark-to-mark placement (HarfBuzz: a tehta after a
    bar against the same tehta without it, the largest over the tehtar), raised if it would still leave less than
    G_CLEAR between the bar and a tehta;
  * fonts without anchor heights (Dan Smith's layout, fonts placed by shaping): the outlines -- h is the least raise
    that leaves G_CLEAR between the letter and every above mark, k_bar the least that leaves it over the bar.
Every value is rounded to whole steps (the anchors: to the nearest; the outlines: up) and kept within 0..H_MAX."""
import os, sys, json, math, collections
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402 rev. 0.16b: all tools/ folders
import params as P

HU = P.U / 2                    # mm of sheet per step
HU_UNITS = 1000.0 / 32          # the same in font units (1000 per em): u = 1000/16
H_MAX = 10
G_CLEAR = 0.10                  # mm: least gap the outline rule leaves
ABOVE = ('a', 'e', 'i', 'o', 'u', 'ddota', 'tilde')        # marks the sheet is let down for
BARS = ('nas', 'nasW')                                     # bars above: they set k_bar
VERSION = 4


def _mark_glyphs(ITEMS):
    return {k: ITEMS['mark:' + k] for k in ABOVE + BARS if ('mark:' + k) in ITEMS and not ITEMS['mark:' + k].get('missing')}


def _gap(a, b):
    if a is None or b is None or a.is_empty or b.is_empty:
        return math.inf
    if a.intersects(b):
        return -a.intersection(b).area ** 0.5        # negative: a measure of the overlap
    return a.distance(b)


def _least_raise(base, mark, step, need, kmax=H_MAX):
    """Least k (0..kmax) such that mark raised by k steps clears base by need; kmax if none does."""
    from shapely import affinity
    for k in range(kmax + 1):
        if _gap(base, affinity.translate(mark, 0, k * step)) >= need:
            return k
    return kmax


def compute(D, slug):
    """D: the data module (ITEMS, CODES, FONTSET, FONT, FONT_ID); slug(name) -> thickened outline in font units."""
    from shapely import affinity
    s = P.EM / 1000.0
    need = G_CLEAR / s                                       # font units
    ITEMS, C = D.ITEMS, D.CODES
    anchored = not (D.FONTSET.get('ds') or D.FONTSET.get('shaped'))
    marks = _mark_glyphs(ITEMS)
    rep = dict(font=D.FONT_ID, anchored=anchored, hu_mm=HU, g_clear=G_CLEAR, letters={}, notes=[])
    # --- the reference height of a tehta: the most common top anchor of the tengwar
    tops = {t['cp']: t['top'][1] for t in C['tengwar'] if not t.get('missing') and t.get('top')}
    top_ref = collections.Counter(round(v) for v in tops.values()).most_common(1)[0][0] if (anchored and tops) else 0.0
    rep['top_ref'] = top_ref
    # --- dy of the above marks and the bars on their types
    dy = {}
    for k, it in marks.items():
        m = next((mm for mm in C['marks'] if mm['key'] == k), None)
        dy[k] = round(top_ref - m['anchor'][1], 1) if (anchored and m is not None) else 0.0
    rep['dy'] = dy
    # a mark of the 'above' set that the font draws under the line (Tengwar Miue's tilde) says nothing of the height
    for k in [k for k in marks if k not in BARS]:
        if slug(marks[k]['glyph']).bounds[3] + dy[k] < 200:
            rep['notes'].append(f"{marks[k]['label']}: drawn under the line, not used for h")
            del marks[k]
    # --- h of every advancing letter
    H = {}
    for key, it in ITEMS.items():
        if it.get('kind') not in ('T',) or it.get('missing') or it.get('glyph') is None:
            continue
        if anchored and key in tops:
            off = tops[key] - top_ref
            h = int(round(off / HU_UNITS))
            how = 'anchor'
        else:
            base = slug(it['glyph'])
            h = 0
            for mk, mit in marks.items():
                if mk in BARS:
                    continue
                mg = affinity.translate(slug(mit['glyph']), it['ax'] - mit['ax'], dy[mk])
                h = max(h, _least_raise(base, mg, HU_UNITS, need))
            off = h * HU_UNITS
            how = 'outline'
        if h < 0:
            rep['notes'].append(f"{it['label']}: the font puts the tehta {off * s:.2f} mm lower; the machine cannot")
            h = 0
        if h > H_MAX:
            rep['notes'].append(f"{it['label']}: {h} steps wanted, {H_MAX} kept")
            h = H_MAX
        H[key] = h
        rep['letters'][str(key)] = dict(label=it['label'], h=h, off_mm=round(off * s, 3), how=how)
    # --- k_bar: over a bar above, on the ordinary letters
    k_font, k_clear = 0, 0
    bar = marks.get('nas')
    ref_keys = [k for k, h in H.items() if h == 0]
    if bar is not None and ref_keys:
        if anchored:
            k_font = _mkmk_raise(D, top_ref)
        bg = slug(bar['glyph'])
        for rk in ref_keys[:12]:
            it = ITEMS[rk]
            b = affinity.translate(bg, it['ax'] - bar['ax'], dy.get('nas', 0.0))
            for mk, mit in marks.items():
                if mk in BARS:
                    continue
                mg = affinity.translate(slug(mit['glyph']), it['ax'] - mit['ax'], dy[mk])
                k_clear = max(k_clear, _least_raise(b, mg, HU_UNITS, need))
    k_bar = min(H_MAX, max(k_font, k_clear))
    rep.update(k_bar=k_bar, k_bar_font=k_font, k_bar_clear=k_clear)
    return H, k_bar, dy, rep


def _mkmk_raise(D, top_ref):
    """The font's own raise of a tehta over a nasal bar (HarfBuzz), in steps, rounded; 0 if the font does not stack."""
    try:
        import uharfbuzz as hb
    except ImportError:
        return 0
    from fontTools.ttLib import TTFont
    tt = TTFont(D.FONT); cmap = tt.getBestCmap(); upem = tt['head'].unitsPerEm
    k = D.CODES.get('k', 1000.0 / upem) if 'k' in D.CODES else 1000.0 / upem
    font = hb.Font(hb.Face(hb.Blob.from_file_path(D.FONT)))

    def yoff(cps):
        b = hb.Buffer(); b.add_codepoints(cps); b.guess_segment_properties(); hb.shape(font, b, {})
        return b.glyph_positions[-1].y_offset
    base = 0xE000
    best = 0.0
    for cp in (0xE040, 0xE046, 0xE044, 0xE04A, 0xE04C, 0xE042):
        if cp not in cmap or 0xE050 not in cmap or base not in cmap:
            continue
        best = max(best, (yoff([base, 0xE050, cp]) - yoff([base, cp])) * k)
    return int(round(best / HU_UNITS))


def load(D, slug):
    """Cached compute(): (H, k_bar, dy, report)."""
    import fcache                          # rev. 0.16a: in the font's CACHE/heights.pkl, under the code's fingerprint
    st = fcache.store(os.path.join(D.CACHE, 'heights.pkl'), D.glyph_fp(os.path.abspath(__file__)))
    key = f'v{VERSION}'
    if key in st:
        return st.get(key)
    out = compute(D, slug)
    st.put(key, out)
    return out
