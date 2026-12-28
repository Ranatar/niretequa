"""rev. 0.15: the report on the height of the tehta for the document -- the values of the font (heights.py), the audit of
the H block (heightblock.audit), what is printed: the gap between a tehta and its letter and between a tehta and the
bar under it, on the machine of 0.14 (one height) and of 0.15, and a figure.
Usage: python3 -I heightreport.py GEN_DIR RENDER_DIR"""
import sys, os, json, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402 rev. 0.16b: all tools/ folders
from shapely import affinity
import params as P
import data as D
import typeblocks as TB
import heights as HT
import heightblock as HB

S = P.EM / 1000.0
TEH = ('a', 'e', 'i', 'o', 'u', 'ddota')


def placed(letter_key, mark_key, raise_steps, bar=False, bar_raise=None):
    """Outlines (font units) as printed: the letter at its origin, the mark with its anchor over the letter's top anchor,
    raised by raise_steps; with bar: the nasal bar between them (struck lowered by k_bar on its type, raised by the
    sheet by max(h, k_bar))."""
    it = D.ITEMS[letter_key]
    H, k_bar, dy, rep = TB.heights()
    L = TB.slug(it['glyph'])
    mi = D.ITEMS['mark:' + mark_key]
    M = affinity.translate(TB.slug(mi['glyph']), it['ax'] - mi['ax'], dy.get(mark_key, 0.0) + raise_steps * HT.HU_UNITS)
    B = None
    if bar:
        bi = D.ITEMS['mark:nas']
        hb = (max(it.get('h', 0), k_bar) - k_bar) if bar_raise is None else bar_raise
        B = affinity.translate(TB.slug(bi['glyph']), it['ax'] - bi['ax'], dy.get('nas', 0.0) + hb * HT.HU_UNITS)
    return L, M, B


def gap_mm(a, b):
    g = HT._gap(a, b)
    return g * S                    # negative: the root of the overlap area, mm


def table():
    H, k_bar, dy, rep = TB.heights()
    rows = []
    for key, it in D.ITEMS.items():
        if it.get('kind') != 'T' or it.get('missing') or it.get('glyph') is None:
            continue
        h = it.get('h', 0)
        g14, g15 = [], []
        for mk in TEH:
            if ('mark:' + mk) not in D.ITEMS or D.ITEMS['mark:' + mk].get('missing'):
                continue
            L, M0, _ = placed(key, mk, 0)
            _, M1, _ = placed(key, mk, h)
            g14.append(gap_mm(L, M0)); g15.append(gap_mm(L, M1))
        rows.append(dict(key=str(key), label=it['label'], h=h, off_mm=rep['letters'].get(str(key), {}).get('off_mm'),
                         gap14=min(g14) if g14 else None, gap15=min(g15) if g15 else None))
    # over the bar, on the ordinary letters and on the raised ones
    bars = []
    for key in [k for k in D.ITEMS if D.ITEMS[k].get('kind') == 'T' and not D.ITEMS[k].get('missing') and D.ITEMS[k].get('glyph')]:
        it = D.ITEMS[key]
        g14, g15 = [], []
        for mk in TEH:
            if ('mark:' + mk) not in D.ITEMS or D.ITEMS['mark:' + mk].get('missing'):
                continue
            L, M0, B0 = placed(key, mk, 0, bar=True, bar_raise=0)          # 0.14: the bar and the tehta at their font places
            _, M1, B1 = placed(key, mk, max(it.get('h', 0), k_bar), bar=True)
            g14.append(gap_mm(B0, M0)); g15.append(gap_mm(B1, M1))
        bars.append(dict(key=str(key), label=it['label'], gap14=min(g14), gap15=min(g15)))
    return rows, bars, k_bar, rep


def figure(fn):
    import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon as MPoly
    H, k_bar, dy, rep = TB.heights()
    cases = [(0xE024, 'a', False, 'silme + a'), (0xE026, 'o', False, 'esse + o'), (0xE000, 'a', True, 'tinco + черта + a'),
             (0xE001, 'e', True, 'parma + черта + e'), (0xE02D, 'i', False, 'halla + i')]
    fig, axs = plt.subplots(2, len(cases), figsize=(2.3 * len(cases), 5.4))
    for j, (key, mk, bar, title) in enumerate(cases):
        it = D.ITEMS[key]
        for i, mode in enumerate(('0.14', '0.15')):
            ax = axs[i, j]
            if mode == '0.14':
                L, M, B = placed(key, mk, 0, bar, bar_raise=0)
            else:
                L, M, B = placed(key, mk, max(it.get('h', 0), k_bar if bar else 0), bar)
            for g, col in ((L, '#1f2430'), (B, '#3d5a80'), (M, '#c0392b')):
                if g is None:
                    continue
                for pg in (g.geoms if hasattr(g, 'geoms') else [g]):
                    ax.add_patch(MPoly(list(pg.exterior.coords), closed=True, fc=col, ec='none', alpha=0.85))
                    for r in pg.interiors:
                        ax.add_patch(MPoly(list(r.coords), closed=True, fc='white', ec='none'))
            ax.set_xlim(-60, 760); ax.set_ylim(-420, 1050); ax.set_aspect('equal'); ax.axis('off')
            if i == 0:
                ax.set_title(title, fontsize=9)
            if j == 0:
                ax.text(-80, 450, {'0.14': 'на одной высоте', '0.15': 'по шрифту'}[mode], rotation=90, va='center', ha='right', fontsize=9)
    fig.tight_layout(); fig.savefig(fn, dpi=200); plt.close(fig)


def tex(rows, bars, k_bar, aud, rep):
    f = lambda v, n=2: ('—' if v is None else (f'{v:.{n}f}'.replace('-', '−').replace('.', '{,}')))
    lines = []
    for r in rows:
        if r['h'] == 0 and (r['gap14'] is None or r['gap14'] >= 0.1):
            continue
        lines.append(f"{r['label']} & {r['h']} & {f(r['h'] * HT.HU)} & {f(r['off_mm'])} & {f(r['gap14'])} & {f(r['gap15'])} \\\\")
    open(paths.tex('tab_height.tex'), 'w').write('\n'.join(lines) + '\n')
    bw14 = min(b['gap14'] for b in bars); bw15 = min(b['gap15'] for b in bars)
    n_bad14 = sum(1 for b in bars if b['gap14'] < 0)
    n_bad15 = sum(1 for b in bars if b['gap15'] < 0)
    mac = dict(hkbar=str(k_bar), hkbarmm=f(k_bar * HT.HU), hbarfont=str(rep['k_bar_font']), hbarclear=str(rep['k_bar_clear']),
               hbarbadold=str(n_bad14), hbarbadnew=str(n_bad15), hbarletters=str(len(bars)), hbarmin=f(bw15),
               haudit=str(sum(1 for a in aud if a['ok'])), hauditn=str(len(aud)), hlraised=str(sum(1 for r in rows if r['h'] > 0)),
               hlmax=str(max(r['h'] for r in rows)), hu=f(HT.HU, 3), hmax=str(HT.H_MAX), hmaxmm=f(HT.H_MAX * HT.HU),
               hrock=f(HB.L_ROCK, 1), hgclear=f(HT.G_CLEAR))
    open(paths.tex('height_num.tex'), 'w').write(''.join(f'\\newcommand{{\\{k}}}{{{v}}}\n' for k, v in mac.items()))
    return mac


if __name__ == '__main__':
    gen, rdir = sys.argv[1], sys.argv[2]
    rows, bars, k_bar, rep = table()
    aud = HB.audit()
    json.dump(dict(letters=rows, bars=bars, k_bar=k_bar, report=rep, audit=aud), open(os.path.join(paths.MODEL, 'height.json'), 'w'),
              ensure_ascii=False, indent=1)
    mac = tex(rows, bars, k_bar, aud, rep)
    os.makedirs(rdir, exist_ok=True)
    figure(os.path.join(rdir, 'height_compare.png'))
    print('height', mac)
