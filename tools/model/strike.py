"""rev. 0.9.2: the blow, checked for every item on the shuttle.

For each item the machine is put at the blow (cycle 168 deg) with the shuttle turned and lifted to the item's code,
exactly as the selector sets it. Then:
  * the chain hammer -> sheet -> ribbon -> type must be closed (FCL distance at most contacts.GAP for each link);
  * the ink: the part of the type faces that the ribbon touches inside the hammer window is projected onto the line
    and compared with the item's own glyphs at their place on the line (from the font, as typeblocks lays them out);
  * nothing else -- no other glyph and no block body -- may come within CLEAR mm of the face inside the hammer window
    widened by MARGIN mm on every side.
Usage: python3 -I strike.py OUT_JSON OUT_TEX"""
import sys, os, json, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402 rev. 0.16b: all tools/ folders
from shapely import affinity
from shapely.ops import unary_union
from shapely.geometry import Polygon, box as sbox
from manifold3d import OpType
import parts as PT, params as P, scenarios as SC, typeblocks as TB, data as D, geo, contacts as CT

CLEAR, MARGIN = 0.3, 0.5          # rev. 0.11: 0.5 (was 0.8): the face grew to -4.2..6.6 mm, the rows are 11.43 mm apart
VERBOSE = __name__ == '__main__'
A_STRIKE = 168.0
ROWS_N = P.NROWS
ONLY = [tuple(map(int, t.split(','))) for t in os.environ.get('STRIKE_ONLY', '').split()]


def expected(k):
    s = P.EM / 1000; base = P.ZP - 0.18 * P.EM
    gs = [affinity.translate(affinity.scale(TB.slug(g), s, s, origin=(0, 0)), x0, base + y0) for g, x0, y0 in TB.item_glyphs(k)]
    return unary_union(gs).buffer(0)


def to_shapely(cs):
    polys = []
    for ring in cs.to_polygons():
        if len(ring) >= 3:
            polys.append(Polygon(ring))
    # even-odd: holes come as separate rings
    g = None
    for pg in polys:
        pg = pg.buffer(0)
        g = pg if g is None else g.symmetric_difference(pg)
    return g if g is not None else Polygon()


def xz(m):
    """Projection of a mesh onto the (x, z) plane."""
    return to_shapely(m.rotate((-90, 0, 0)).project())


def shell(r0, r1, z0, z1):
    return geo.zcyl(0, P.AXIS_Y, z0, z1, r1, 1440) - geo.zcyl(0, P.AXIS_Y, z0 - 1, z1 + 1, r0, 1440)


def run(progress=None):
    L = D.shuttle_layout()
    x0, x1, hz0, hz1 = PT.hammer_face()
    win = geo.box(x0, x1, -20, 5, hz0, hz1)
    wide = geo.box(x0 - MARGIN, x1 + MARGIN, -20, 5, hz0 - MARGIN, hz1 + MARGIN)
    ink_shell = shell(P.R_FACE - 0.08, P.R_FACE + 0.05, hz0 - 3, hz1 + 3)
    near_shell = shell(P.R_FACE - CLEAR, P.R_FACE + 0.05, hz0 - 3, hz1 + 3)
    out = []
    if progress:
        progress.note(f"Проверка удара по литерам · рядов {ROWS_N}")
    for srow in range(1, ROWS_N + 1):
        for m in range(P.NPOS):
            k = L[srow - 1][m]
            if k is None or (ONLY and (srow, m) not in ONLY) or D.ITEMS[k].get('missing'):
                continue
            st = SC.cycle_state(A_STRIKE, m, srow - 1)
            dx = -st.slide()
            ps = PT.shuttle(st) + PT.hammer(st, dx) + PT.carriage(st) + PT.ribbon(st)
            ps = PT.press_all(ps, st)
            by = {p.name: p.mesh for p in ps}
            blocks = geo.Manifold.batch_boolean([by[f'type block {i}'] for i in range(P.NPOS)], OpType.Add)
            d_hp, o_hp = CT.measure(by['hammer'], by['paper'])
            d_pr, o_pr = CT.measure(by['paper'], by['ribbon'])
            d_rt, o_rt = CT.measure(by['ribbon'], by[f'type block {m}'])
            exp = expected(k)
            ink = xz(blocks ^ ink_shell ^ win)
            exp_w = exp.intersection(sbox(x0, hz0, x1, hz1))
            miss = exp_w.difference(ink.buffer(0.06)).area
            extra = ink.difference(exp.buffer(0.06)).area
            outside = exp.area - exp_w.area
            # anything else close to the face in the widened window
            prism = geo.shapely_to_cs(exp.buffer(0.15)).extrude(30).rotate((90, 0, 0)).translate((0, 10, 0))
            foreign = ((blocks ^ near_shell ^ wide) - prism).volume()
            it = D.ITEMS[k]
            r = dict(item=str(k), label=it.get('label') or it['glyph'], srow=srow, m=m,
                     gap_hp=round(d_hp, 3), gap_pr=round(d_pr, 3), gap_rt=round(d_rt, 3), ovl=round(max(o_hp, o_pr, o_rt), 3),
                     area=round(exp.area, 2), miss=round(miss, 3), extra=round(extra, 3), outside=round(outside, 3),
                     foreign=round(foreign, 3))
            r['ok'] = (max(d_hp, d_pr, d_rt) <= CT.GAP and r['ovl'] <= CT.OVL and miss <= 0.02 * exp.area + 0.05
                       and extra <= 0.05 and outside <= 0.01 and foreign <= 0.01)
            out.append(r)
            if VERBOSE:
                print(r, flush=True)
            elif progress and not r['ok']:
                progress.note(f"  Удар · {r['label']} · ряд {srow}, позиция {m} · "
                              f"зазоры {d_hp:.3f}/{d_pr:.3f}/{d_rt:.3f} мм, "
                              f"пропуск {miss:.3f}, лишнее {extra:.3f}, за окном {outside:.3f} мм², "
                              f"чужая литера {foreign:.3f} мм³")
        if progress:
            progress.count("Ряды проверки удара", srow, ROWS_N,
                           f"литер проверено {len(out)}", every=1)
    return out


def tex(res, fn):
    bad = [r for r in res if not r['ok']]
    lines = [f'% generated by strike.py: {len(res)} items, {len(bad)} failing']
    for r in res:
        lab = r['label'].replace('_', r'\_').replace('&', r'\&').replace('#', r'\#')
        lines.append(f"{r['srow']} & {r['m']} & {lab} & {r['gap_rt']:.2f} & {r['area']:.1f} & {r['miss']:.2f} & "
                     f"{r['extra']:.2f} & {r['foreign']:.2f} & {'да' if r['ok'] else '\\textbf{нет}'} \\\\")
    open(fn, 'w').write('\n'.join(lines) + '\n')


if __name__ == '__main__':
    res = run()
    json.dump(res, open(sys.argv[1], 'w'), ensure_ascii=False, indent=1)
    tex(res, sys.argv[2])
    bad = [r for r in res if not r['ok']]
    print(f'{len(res)} items, {len(bad)} failing')


def figure(fn, srow=6, m=4):
    """Two sections through the blow of one item: across the line (plane z = mid-height of the ink, seen from above)
    and along it (plane x through the ink, seen from the side)."""
    import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon as MPoly
    st = SC.cycle_state(A_STRIKE, m, srow - 1)
    ps = PT.press_all(PT.shuttle(st) + PT.hammer(st, -st.slide()) + PT.carriage(st) + PT.ribbon(st), st)
    by = {p.name: p.mesh for p in ps}
    x0, x1, z0, z1 = PT.hammer_face()
    base = P.ZP - 0.18 * P.EM
    col = {'hammer': '#c8705a', 'paper': '#d9d4c0', 'ribbon': '#2b2b33', 'type': '#7f8fa6', 'active': '#3d5a80'}
    sel = [('hammer', by['hammer'], col['hammer']), ('paper', by['paper'], col['paper']), ('ribbon', by['ribbon'], col['ribbon'])]
    for i in (m - 1, m, m + 1):
        if 0 <= i < P.NPOS:
            sel.append((f'block {i}', by[f'type block {i}'], col['active'] if i == m else col['type']))
    fig, ax = plt.subplots(1, 2, figsize=(10.5, 4.2), gridspec_kw=dict(width_ratios=[2.6, 1]))
    zc = base + 1.6
    for nm, mesh, c in sel:                       # plane z = zc, axes (x, y)
        for ring in mesh.slice(zc).to_polygons():
            ax[0].add_patch(MPoly(ring, closed=True, fc=c, ec='k', lw=0.3))
    ax[0].set_xlim(x0 - 6, x1 + 6); ax[0].set_ylim(-4.5, 2.5); ax[0].set_aspect('equal')
    ax[0].axvline(x0, color='r', lw=0.5, ls='--'); ax[0].axvline(x1, color='r', lw=0.5, ls='--')
    ax[0].set_title(f'сечение по z = {zc - base:.1f} мм над линией, вид сверху', fontsize=9)
    ax[0].set_xlabel('x вдоль строки, мм'); ax[0].set_ylabel('y, мм (лист — y = 0)')
    exp = expected(D.shuttle_layout()[srow - 1][m])
    xs = exp.centroid.x
    for nm, mesh, c in sel:                       # plane x = xs, axes (y, z)
        cut = mesh.transform([[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0]])   # (x, y, z) -> (y, z, x)
        for ring in cut.slice(xs).to_polygons():
            ax[1].add_patch(MPoly(ring, closed=True, fc=c, ec='k', lw=0.3))
    ax[1].set_xlim(-4.5, 2.5); ax[1].set_ylim(base - 4.5, base + 8); ax[1].set_aspect('equal')
    ax[1].axhline(z0, color='r', lw=0.5, ls='--'); ax[1].axhline(z1, color='r', lw=0.5, ls='--')
    ax[1].set_title(f'сечение по x = {xs:.1f} мм, вид сбоку', fontsize=9)
    ax[1].set_xlabel('y, мм'); ax[1].set_ylabel('z, мм')
    for a in ax:
        a.tick_params(labelsize=7)
    fig.tight_layout(); fig.savefig(fn, dpi=220); plt.close(fig)
