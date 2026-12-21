"""Machine data: characters, keyboard and the shuttle arrangement used by the 3D model (rev. 0.5).
rev. 0.11: the font of the shuttle is chosen by the environment variable TPM_FONT (an id of tools/font/fontsets.py,
default alcarin). Alcarin's codes come from data/codes.json (tools/font/measure.py), another font is measured by
tools/font/fontprof.py on import. Nothing is written here (before 0.11 this module ran gen_shuttle.py, which rewrote
gen/stats.json and made `make` rebuild the model every time)."""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE); ROOT = os.path.dirname(TOOLS)
sys.path.insert(0, TOOLS)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402 rev. 0.16b: all tools/ folders
import layout as lay
import fontsets
from items import build_items, ADV, QUENYA, SINDARIN
sys.path.insert(0, HERE)
import params as P
from fontTools.ttLib import TTFont

FONT_ID = os.environ.get('TPM_FONT', 'alcarin')
FONTSET = fontsets.BY_ID[FONT_ID]
FONT = os.path.join(ROOT, FONTSET['file'])
if FONT_ID == 'alcarin':
    CODES = json.load(open(os.path.join(ROOT, 'data', 'codes.json')))
    _F = TTFont(FONT)
    import glyphvar
    GLYPHSET = glyphvar.VarGlyphSet(_F.getGlyphSet(), CODES.get('synth'))      # rev. 0.14: marks raised into lambe
    PROFILE = None
    CACHE = os.path.join(ROOT, 'gen', 'model_cache')
else:
    import fontprof
    if FONTSET.get('legacy'):       # rev. 0.17: a font in a layout of its own, read by the workshop's reviewed map
        import legacy_map
        _MAP = next(x for x in json.load(open(os.path.join(ROOT, 'data', 'legacy-glyph-maps.json'), encoding='utf-8'))['sources']
                    if x['id'] == FONT_ID)
        _R, CODES = legacy_map.fit(FONT, _MAP)
    else:
        _R, CODES = fontprof.fit(FONT)
    if CODES is None:
        raise SystemExit(f'{FONT_ID}: {_R["why"]}')
    _F = None
    GLYPHSET = fontprof.glyphset(_R, CODES)
    PROFILE = dict(scale=CODES['scale'], k=CODES['k'], issues=CODES['issues'], pad=CODES['pad'], shift=CODES['shift'],
                   missing=CODES['missing'], shrunk=CODES['shrunk'], warn=CODES['warn'], name=_R['name'])
    CACHE = os.path.join(ROOT, 'gen', 'model_cache', 'font-' + FONT_ID)
os.makedirs(CACHE, exist_ok=True)


def glyph_fp(*more):
    """rev. 0.16a: fingerprint of what the glyph caches are made from (fcache.py): the glyph code, this loader, the font,
    the codes; `more` -- the files of the cache's own code."""
    import fcache
    t = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
    files = [os.path.join(t, 'font', f) for f in ('thicken.py', 'glyphgeom.py', 'glyphvar.py', 'fontprof.py')] + \
        [os.path.abspath(__file__), FONT, os.path.join(ROOT, 'data', 'codes.json')] + list(more)
    if FONTSET.get('legacy'):       # rev. 0.17
        files += [os.path.join(t, 'font', 'legacy_map.py'), os.path.join(ROOT, 'data', 'legacy-glyph-maps.json')]
    return fcache.fingerprint(files, extra=FONT_ID)


def fsname(s):
    """rev. 0.14: cache file names safe for case-insensitive file systems (Android storage, Windows, macOS):
    capital A -> ^a, non-ASCII -> ~hhhh, so slug_n and slug_N no longer collide."""
    return ''.join(('^' + c.lower()) if c.isascii() and c.isupper() else c if c.isascii() else f'~{ord(c):04x}' for c in s)
ITEMS, MARK_AX = build_items(CODES, _F)
U_FONT = CODES['U']
G = dict(QUENYA=QUENYA, SINDARIN=SINDARIN)
ROWS, LEGENDS = lay.ROWS, lay.LEGENDS


def key_slot(r, c):
    """Keyboard row r (0 = back) and column c -> lever index n (pitch 4.75 mm) and shuttle position m.
    rev. 0.6: one shuttle position per keyboard column."""
    n = 4 * c + r            # x = 19c + 4.75r
    return n, c


def shuttle_row(r, tier):
    """Shuttle row 1..8 (1 = top) for keyboard row r and tier (0 lower register, 1 upper); rev. 0.8: rows by frequency."""
    return P.ROW_CODE[r] + 4 * tier + 1


def shuttle_layout():
    """rows[srow-1][m] = item key or None."""
    rows = [[None] * 11 for _ in range(8)]
    for r, rw in enumerate(ROWS):
        for c, pair in enumerate(rw):
            _, m = key_slot(r, c)
            for tier in (0, 1):
                rows[shuttle_row(r, tier) - 1][m] = pair[tier]
    return rows
