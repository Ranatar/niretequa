"""rev. 0.11: build and check one font set of the shuttle: 11 type blocks and 11 code combs.
Usage: TPM_FONT=<id> python3 -I fontset.py OUT_DIR [--shapes]     (id from tools/font/fontsets.py)
--shapes: only the files of the shapes (stl/, web.bin, marks.json) made again, the checks and their report left as they
are: after a change of what is put on the finished shapes (the numbers), not of the shapes.

Writes OUT_DIR/<id>/:
  report.json   the fit (scale, padded and shifted cells, shrunk signs, missing signs), the codes of every cell, the
                reading audit (ray casting, as for Alcarin), the ink of every cell against the hammer window (after
                thickening), mass and inertia of the set;
  stl/          type_block_<m>.stl and code_comb_<m>.stl laid on the bed;
  marks.json    the numbers of the blocks (1320-07: the block's, as in the machine's own set, and the set's) and the notches
                of the combs (partnum.py, reader.comb_notches), in the machine's coordinates: the STEP files take them;
  web.json/.bin the blocks and combs at rest in machine coordinates (the page swaps them in), the items of every
                cell and key, the glyph outlines.
Everything else of the machine is the same for all sets; Alcarin's set is the one in the model."""
import sys, os, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402 rev. 0.16b: all tools/ folders
from tpm_progress import Console

progress = Console("шрифты")
import numpy as np
from fontTools.pens.svgPathPen import SVGPathPen
from fontTools.pens.boundsPen import BoundsPen
import params as P
import data as D
import typeblocks as TB
import reader as RD
import parts as PT
import geo
import trimesh

out_root = sys.argv[1]
SHAPES = '--shapes' in sys.argv
fid = D.FONT_ID
out = os.path.join(out_root, fid)
os.makedirs(os.path.join(out, 'stl'), exist_ok=True)
progress.note(f"Набор {fid} · {D.FONTSET['name']} · вывод в {out}")
Q = 0.02

# ---------------------------------------------------------------- codes of the cells and the machine's limits
progress.note("Раскладка, коды ячеек и высоты техт")
H_, K_BAR, MDY, HREP = TB.heights()          # rev. 0.15: the tehta's height of every letter and k_bar of the set
L = D.shuttle_layout()
cells, bad = [], []
for r in range(P.NROWS):
    for m in range(P.NPOS):
        k = L[r][m]
        if k is None:
            continue
        it = D.ITEMS[k]
        c = dict(row=r + 1, pos=m, key=str(k), label=it['label'], kind=it['kind'], missing=bool(it.get('missing')))
        if it['kind'] in D.ADV:
            c.update(w=it['w'], b=it['b'], c=it['c'], h=it.get('h', 0))
            ok = 4 <= it['w'] <= 16 and 0 <= it['b'] <= 8 and 0 <= it['c'] <= 9 and 0 <= it.get('h', 0) <= 10
            if not ok:
                bad.append(c)
        cells.append(c)

if not SHAPES:
    # ink after thickening against the hammer window (the face is Alcarin's for every set)
    hx0, hx1, hz0, hz1 = PT.hammer_face()
    base = P.ZP - 0.18 * P.EM
    progress.note("Проверка окна молотка")
    ext = TB.extents()
    win = []
    for k, (x0, x1, z0, z1) in ext.items():
        o = dict(key=k, x=[round(x0 * P.U - hx0, 3), round(hx1 - x1 * P.U, 3)], z=[round(base + z0 - hz0, 3), round(hz1 - base - z1, 3)])
        o['ok'] = min(o['x'] + o['z']) >= -0.02
        win.append(o)

    # reading: every advancing cell, nine rays per feeler (reader.audit)
    progress.note("Проверка чтения кодовых гребёнок щупами")
    aud = RD.audit(progress=progress)
    n_bad_read = sum(1 for a in aud if not a['ok'])
    mass, inertia = RD.mass_inertia()
    # the blow for every cell, as for Alcarin (strike.py): the chain hammer - sheet - ribbon - type closes, the ink is the
    # cell's own glyph inside the window, nothing else near the face
    import strike as SK
    sres = SK.run(progress=progress)
    n_bad_strike = sum(1 for r in sres if not r['ok'])

    # blocks: mass (PETG, solid) and inertia about the shuttle axis
    mb = ib = 0.0
    for m in range(P.NPOS):
        V, F = geo.to_arrays(TB.block_home(m))
        tm = trimesh.Trimesh(V, F, process=False); tm.density = 1.27e-3
        mb += tm.mass
        c = tm.center_mass; I = tm.moment_inertia
        ib += (I[2, 2] + tm.mass * (c[0] ** 2 + (c[1] - P.AXIS_Y) ** 2)) * 1e-3     # g mm2 -> kg mm2

    rep = dict(id=fid, name=D.FONTSET['name'], author=D.FONTSET['author'], lic=D.FONTSET['lic'], file=D.FONTSET['file'],
               profile=D.PROFILE, cells=cells, code_bad=bad, window=[w for w in win if not w['ok']],
               window_margin=round(min(min(w['x'] + w['z']) for w in win), 3),
               read=dict(n=len(aud), bad=n_bad_read, fails=[a for a in aud if not a['ok']]),
               strike=dict(n=len(sres), bad=n_bad_strike, fails=[r for r in sres if not r['ok']]),
               combs=dict(mass_g=round(float(mass), 1), I_kgmm2=round(float(inertia), 1)), blocks=dict(mass_g=round(float(mb), 1), I_kgmm2=round(float(ib), 1)),
               ranges=dict(w=[min(c['w'] for c in cells if 'w' in c), max(c['w'] for c in cells if 'w' in c)],
                           b=[min(c['b'] for c in cells if 'b' in c), max(c['b'] for c in cells if 'b' in c)],
                           c=[min(c['c'] for c in cells if 'c' in c), max(c['c'] for c in cells if 'c' in c)],
                           h=[min(c['h'] for c in cells if 'h' in c), max(c['h'] for c in cells if 'h' in c)]),
               height=dict(k_bar=K_BAR, k_bar_font=HREP['k_bar_font'], k_bar_clear=HREP['k_bar_clear'], anchored=HREP['anchored'],
                           raised={v['label']: v['h'] for v in HREP['letters'].values() if v['h'] > 0}, notes=HREP['notes'], dy=MDY))
    rep['ok'] = not bad and not rep['window'] and n_bad_read == 0 and n_bad_strike == 0
    json.dump(rep, open(os.path.join(out, 'report.json'), 'w'), ensure_ascii=False, indent=1)

    # the sheet of the axes (every tengwa with its tehta and dot below where the machine puts them)
    import subprocess
    progress.note('Подготовка листа осей глифов')
    subprocess.run([sys.executable, '-I', os.path.join(paths.TOOLS, 'font', 'fontaxes.py'),
                    os.path.join(D.ROOT, D.FONTSET['file']), os.path.join(out, 'axes.png'), fid], check=True)

# ---------------------------------------------------------------- the holes of the ring's screws
# rev. 0.23: every block is held on the font ring by M2 screws, and the machine's own set has their holes (bores.py); the STL of the
# swap sets were laid out from the plain block and had none
machine = PT.build(PT.State())


def drilled():
    """{m: the block where it stands in the machine, with the holes of the screws that stand in it}"""
    screws = [p for p in machine if p.name.startswith('screw ')]; blocks = {m: next(p.mesh for p in machine if p.name == f'type block {m}') for m in range(P.NPOS)}; out = {}
    for m in range(P.NPOS):
        b = blocks[m]; bb = b.bounding_box(); n = 0
        for p in screws:
            c = p.cut if getattr(p, 'cut', None) is not None else p.mesh; q = c.bounding_box()
            if all(q[k] < bb[k + 3] and bb[k] < q[k + 3] for k in range(3)) and (b ^ c).volume() > 1e-3:
                b = b - c; n += 1
        assert n, f'type block {m}: no screw holds it'
        out[m] = b
    return out


HOLED = drilled()


def bed(m):
    """TB.block_print_bed of the drilled block"""
    b = geo.rotz(HOLED[m], -TB.home_angle(m), 0, P.AXIS_Y).rotate((90, 0, 0)); lo = b.bounding_box()[:3]
    return b.translate((-lo[0], -lo[1], -lo[2]))


# ---------------------------------------------------------------- the numbers
import partnum
_NO = {r['names'][0]: r['num'] for r in json.load(open(os.path.join(D.ROOT, 'gen', 'model', 'printable.json'), encoding='utf-8'))
       if r['names'][0].startswith('type block ')}          # the blocks' numbers in the machine
MARKS = {}                                                  # {part: [marks in the machine's coordinates]}


def numbered(nm, mesh):
    """the piece on the bed with its number or its notches; where they are in the machine goes to MARKS"""
    m = int(nm.rsplit('_', 1)[1]); block = nm.startswith('type')
    k = partnum.place(mesh, _NO[f'type block {m}'] + (f"-{D.FONTSET['no']:02d}" if D.FONTSET['no'] else '')) if block else RD.comb_notches(m)
    assert k, f'{nm}: no place for the number'
    p = HOLED[m] if block else next(q.mesh for q in machine if q.name == f'code comb {m}')
    Rt = partnum.register(*geo.to_arrays(mesh), *geo.to_arrays(p))
    assert Rt, f'{nm}: the printed piece is not found in the machine'
    MARKS[nm.rsplit('_', 1)[0].replace('_', ' ') + f' {m}'] = [partnum.moved(k, *Rt)]
    v = mesh.volume(); out = partnum.cut(mesh, [k])
    assert v - out.volume() > 1.0, f'{nm}: the number is not in the piece'
    return out


# ---------------------------------------------------------------- STL on the bed
for m in progress.track("Экспорт блоков и гребёнок в STL", range(P.NPOS), every=1):
    for nm, mesh in ((f'type_block_{m}', bed(m)), (f'code_comb_{m}', RD.comb_print_bed(m))):
        mesh = numbered(nm, mesh)
        d = mesh.decompose(); solid_ = [x for x in d if x.volume() > 1e-3]
        if len(solid_) < len(d):                              # rev. 0.23: a chip of a few um beside the body (Formal, block 8)
            assert len(solid_) == 1, nm; mesh = solid_[0]
        V, F = geo.to_arrays(geo.clean(mesh))                 # rev. 0.18f: no micro edges, no needles
        if geo.faults(V, F):                                  # rev. 0.23: a needle clean() may not take away (Telcontar Bold, block 7): details under 1 um go first
            m1 = geo.clean(mesh.simplify(1e-3)); assert abs(m1.volume() / mesh.volume() - 1) < 1e-4, nm; V, F = geo.to_arrays(m1)
        assert not geo.faults(V, F), f'{nm}: {geo.faults(V, F)}'
        trimesh.Trimesh(V, F, process=False).export(os.path.join(out, 'stl', nm + '.stl'))

json.dump({n: [dict(k, A=[[round(float(x), 6) for x in r] for r in k['A']]) for k in ks] for n, ks in MARKS.items()},
          open(os.path.join(out, 'marks.json'), 'w'), ensure_ascii=False, separators=(',', ':'))
progress.note("Подготовка геометрии и контуров глифов для страницы")
# ---------------------------------------------------------------- page data
ps = [p for p in machine if p.name.startswith('type block ') or p.name.startswith('code comb ')]
parts_, geoms, blob = [], [], bytearray()
for p in ps:
    V, F = geo.to_arrays(partnum.cut(HOLED[int(p.name.split()[-1])] if p.name.startswith('type block ') else p.mesh, MARKS[p.name]))      # with the screw's hole and the number
    o = V.min(0)
    q = np.round((V - o) / Q).astype(np.int32)
    assert q.max() < 65535
    idx = F.astype(np.uint16 if len(V) < 65536 else np.uint32)
    while len(blob) % 4:
        blob.append(0)
    geoms.append([len(blob), len(V), int(F.size), bool(idx.dtype == np.uint32)])
    blob += q.astype(np.uint16).tobytes()
    while len(blob) % 4:
        blob.append(0)
    blob += idx.tobytes()
    parts_.append(dict(n=p.name, o=[round(float(v), 3) for v in o], geo=len(geoms) - 1))
open(os.path.join(out, 'web.bin'), 'wb').write(bytes(blob))


if SHAPES:                                                  # the rest of the page's data as it was
    web = json.load(open(os.path.join(out, 'web.json'), encoding='utf-8'))
    web.update(parts=parts_, geoms=geoms)
    json.dump(web, open(os.path.join(out, 'web.json'), 'w'), ensure_ascii=False, separators=(',', ':'))
    print(fid, 'shapes', len(blob) / 1e6, 'MB')
    sys.exit(0)


def item_json(k):
    if k is None:
        return None
    it = D.ITEMS[k]
    d = dict(kind=it['kind'], label=it.get('label', ''), glyph=it.get('glyph'), ax=it.get('ax', 0.0), w=it.get('w', 0))
    if it.get('missing'):
        d['missing'] = True
    if it['kind'] in D.ADV:
        d.update(a=it['a'], b=it['b'], c=it['c'], h=it.get('h', 0))
        if it['kind'] == 'C':
            d.update(mark=it.get('mark'), max=D.MARK_AX.get(it.get('mark'), 0.0))
    else:
        d.update(below=bool(it.get('below')), dy=round(TB.mark_dy(k), 3), bar=TB.is_bar(k))
    return d


keys = {}
for r, rw in enumerate(D.ROWS):
    for c, (lo, up) in enumerate(rw):
        n, _ = D.key_slot(r, c)
        keys[n] = dict(lo=item_json(lo), up=item_json(up))
names = set()
for it in D.ITEMS.values():
    for g in (it.get('glyph'), it.get('mark')):
        if g:
            names.add(g)
gs = D.GLYPHSET
paths, bbox = {}, {}
for nm in sorted(names):
    pen = SVGPathPen(gs); gs[nm].draw(pen); paths[nm] = pen.getCommands()
    bp = BoundsPen(gs); gs[nm].draw(bp); bbox[nm] = [round(v) for v in (bp.bounds or (0, 0, 0, 0))]
web = dict(id=fid, name=D.FONTSET['name'], author=D.FONTSET['author'], Q=Q, parts=parts_, geoms=geoms, keys=keys,
           LAYOUT=[[item_json(k) for k in row] for row in L], paths=paths, bbox=bbox,
           info=dict(scale=(D.PROFILE or {}).get('scale', 1.0), missing=(D.PROFILE or {}).get('missing', []),
                     pad=len((D.PROFILE or {}).get('pad', [])), shift=len((D.PROFILE or {}).get('shift', [])),
                     shrunk=(D.PROFILE or {}).get('shrunk', []) if D.PROFILE else [], ok=rep['ok'],
                     k_bar=K_BAR, read=f"{len(aud) - n_bad_read}/{len(aud)}", strike=f"{len(sres) - n_bad_strike}/{len(sres)}", ranges=rep['ranges']))
if D.PROFILE:
    web['info']['shrunk'] = [x[0] for x in D.CODES.get('shrunk', [])]
json.dump(web, open(os.path.join(out, 'web.json'), 'w'), ensure_ascii=False, separators=(',', ':'))
print(fid, 'ok' if rep['ok'] else 'FAIL', 'read', f"{len(aud) - n_bad_read}/{len(aud)}", 'strike', f"{len(sres) - n_bad_strike}/{len(sres)}", 'window margin', rep['window_margin'],
      'codes w/b/c', rep['ranges'], 'combs', rep['combs'], 'blocks', rep['blocks'], len(blob) / 1e6, 'MB')
