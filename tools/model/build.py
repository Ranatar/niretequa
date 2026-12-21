"""Build the TPM-2 layout model: checks, bill of materials, printable STL, assembly GLB and pictures.
Usage: python3 -I build.py OUT_DIR GEN_DIR"""
import sys, os, json, math, hashlib, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402 rev. 0.16b: all tools/ folders
from tpm_progress import Console

progress = Console("модель")
progress.note("Загрузка данных и модулей модели")
import numpy as np
import trimesh
from manifold3d import Manifold
import params as P
import parts as PT
import geo, checks, render, relief, contacts, strike
import scenarios

out, gen = sys.argv[1:3]
os.makedirs(os.path.join(out, 'stl'), exist_ok=True)
for _f in os.listdir(os.path.join(out, 'stl')):          # no stale files from an earlier revision
    os.remove(os.path.join(out, 'stl', _f))
os.makedirs(os.path.join(out, 'renders'), exist_ok=True)
t0 = time.time()
progress.note(f"Построение деталей в покое · вывод в {out}")
REST = PT.State()
parts = PT.build(REST)
progress.note(f"Построено деталей {len(parts)}")
_empty = [p.name for p in parts if p.mesh.is_empty() or p.mesh.volume() < 1e-6]
assert not _empty, f'empty parts: {_empty}'

# ------------------------------------------------------------------ checks
progress.note("Проверка пересечений в покое")
rest_int = checks.interferences(parts)
progress.note(f"Пересечений в покое {len(rest_int)}")
scen = scenarios.run(verbose=False, progress=progress)
nstates = {'shuttle': 11 * 21, 'slide': 3 * 3 * 5, 'carriage': 18, 'keys': 2 * 2 * len(PT.key_list()), 'cycle': 36 * 4, 'marks': (9 + 10) * 3 * 2,
           'escape': len(scenarios.escape_states()),
           'read': 2 * sum(1 for m in range(P.NPOS) for r in range(P.NROWS) if __import__('reader').cell_code(m, r) is not None),
           'idle': 36 * 3, 'height': 3 * 3 + 2 * 3 + 1 + 5}
# rev. 0.9c: contact audit of the driving pairs
cont = contacts.run(progress=progress)
json.dump(cont, open(os.path.join(out, 'contacts.json'), 'w'), ensure_ascii=False, indent=1)
open(paths.tex('tab_contacts.tex'), 'w').write(contacts.tex(cont))
print('contacts', len(cont), 'failed', sum(1 for r in cont if not r['ok']))
# rev. 0.9.2: the blow for every item: chain closed, the ink is the item's own glyph, nothing foreign near the face
strk = strike.run(progress=progress)
json.dump(strk, open(os.path.join(out, 'strike.json'), 'w'), ensure_ascii=False, indent=1)
strike.tex(strk, paths.tex('tab_strike.tex'))
print('strike', len(strk), 'failed', sum(1 for r in strk if not r['ok']))
os.makedirs(os.path.join(out, 'renders'), exist_ok=True)
strike.figure(os.path.join(out, 'renders', 'strike.png'))
# rev. 0.15: the height of the tehta -- values of the font, the audit of the H block, the comparison figure
import heightreport as HR
progress.note("Проверка высоты техт и подготовка рисунка")
_hrows, _hbars, _hk, _hrep = HR.table()
_haud = __import__('heightblock').audit()
json.dump(dict(letters=_hrows, bars=_hbars, k_bar=_hk, report=_hrep, audit=_haud), open(os.path.join(out, 'height.json'), 'w'),
          ensure_ascii=False, indent=1)
print('height', HR.tex(_hrows, _hbars, _hk, _haud, _hrep))
HR.figure(os.path.join(out, 'renders', 'height_compare.png'))
print('rest interferences', len(rest_int), {k: len(v) for k, v in scen.items()}, round(time.time() - t0))

# ------------------------------------------------------------------ rev. 0.15: holes for the parts that sit in others
import bores, dataclasses
progress.note("Расчёт посадочных отверстий для печатных деталей и вида сборки")
_cuts, _left = bores.plan(parts)
_stl_m, _split_s = bores.apply(parts, _cuts, 'stl')
_view_m, _split_v = bores.apply(parts, _cuts, 'view')
json.dump(dict(cuts=_cuts, left=_left, split=sorted(set(map(tuple, _split_s + _split_v)))), open(os.path.join(out, 'bores.json'), 'w'),
          ensure_ascii=False, indent=1)
_no_rebuild = []
_by0 = {p.name: p for p in parts}
def _rebored(p):
    # rev. 0.16c: a case panel or pillar printed with its silver pieces is rebuilt when only those got holes, too
    inl_names = [n for n in getattr(p.printable, 'inlays', []) if n in _by0]
    if p.name not in _stl_m and not any(n in _stl_m for n in inl_names):
        return p
    q = dataclasses.replace(p, mesh=_stl_m.get(p.name, p.mesh))
    if p.printable is not None:
        if hasattr(p.printable, 'rebuild') and inl_names:
            inls = [_stl_m.get(n, _by0[n].mesh) for n in inl_names]
            q.printable = (lambda f, m, il: (lambda: f(m, il)))(p.printable.rebuild, q.mesh, inls)
        elif hasattr(p.printable, 'rebuild'):
            q.printable = (lambda f, m: (lambda: f(m)))(p.printable.rebuild, _stl_m[p.name])
        else:
            # rev. 0.16b: the laying out found from the part as built (a rigid motion of the same vertices) and put on
            # the part with its holes and bosses
            import fasteners as _F
            base = getattr(p, '_pre', None) or p.mesh
            P0 = p.printable()
            A, B = _F._verts(base), _F._verts(P0)
            Rt = None
            if len(A) == len(B):
                ca, cb = A.mean(0), B.mean(0)
                U_, _s, Vt = np.linalg.svd((A - ca).T @ (B - cb))
                dd = np.sign(np.linalg.det(Vt.T @ U_.T))
                R = Vt.T @ np.diag([1.0, 1.0, dd]) @ U_.T
                t = cb - R @ ca
                if np.abs(A @ R.T + t - B).max() < 0.02:
                    Rt = (R, t)
            if Rt is not None:
                q.printable = (lambda m, Rt: (lambda: _F._moved(m, Rt)))(_stl_m[p.name], Rt)
            else:
                _no_rebuild.append(p.name)
    return q
stl_parts = [_rebored(p) for p in parts]
view_parts = [dataclasses.replace(p, mesh=_view_m[p.name]) if p.name in _view_m else p for p in parts]
print('bores: cut', len(_cuts), 'left', len(_left), 'split', len(_split_s) + len(_split_v), 'printables not rebuilt', _no_rebuild)

# ------------------------------------------------------------------ BOM
DENS = 1.27e-3      # g/mm3, PETG
bom = {}
for p in stl_parts:
    if p.bom is None:
        continue
    b = bom.setdefault(p.bom, dict(id=p.bom, kind=p.kind, group=p.group, mat=p.mat, note=p.note, qty=0, vol=0.0, names=[]))
    b['qty'] += 1; b['vol'] += p.mesh.volume(); b['names'].append(p.name)

# printable unique shapes (a part may be printed in several pieces)
uniq = {}
for p in stl_parts:
    if p.kind != 'print':
        continue
    pcs = p.printable() if p.printable else p.mesh
    pcs = pcs if isinstance(pcs, list) else [pcs]
    for pi, m in enumerate(pcs):
        V = np.asarray(m.to_mesh().vert_properties)[:, :3]
        Vn = np.round(V - V.min(0), 2)
        Vn = Vn[np.lexsort(Vn.T[::-1])]
        sig = (p.bom, hashlib.md5(Vn.tobytes()).hexdigest())
        if (p.bom or '').startswith('case_seam_'):
            # rev. 0.16b: the seam plates are one shape each kind wherever they sit (the triangulation of the posed
            # plate differs; its size, volume and holes do not)
            sig = (p.bom, round(m.volume(), 0), tuple(np.round(np.sort(V.max(0) - V.min(0)), 1)), len(m.decompose()))
        keep = p.printable is not None and p.bom not in ('comb', 'comb_space')
        u = uniq.setdefault(sig, dict(bom=p.bom, mesh=m, names=[], vol=m.volume(), keep=keep, piece=pi, npcs=len(pcs)))
        u['names'].append(p.name)
print('unique printable shapes', len(uniq))

fit_rows = []
SAFE = lambda t: ''.join(c if (c.isascii() and (c.isalnum() or c in '_+.-')) else '_' for c in t)
# rev. 0.16b: numbers NNDD by the order of assembly, frozen in data/numbers.json (numbering.py)
import numbering
_grp = {p.name: p.group for p in stl_parts}
_key = {sig: numbering.key(u['bom'], u['names'], u['piece'] if u['npcs'] > 1 else 0) for sig, u in uniq.items()}
_num = numbering.assign(sorted(((_key[sig], u['names']) for sig, u in uniq.items()), key=lambda kn: kn[0]), _grp)
numbered_shapes = sorted(uniq.items(), key=lambda kv: _num[_key[kv[0]]])
for i, (sig, u) in enumerate(progress.track("Нумерация и экспорт STL", numbered_shapes,
                                           describe=lambda row: row[1]['names'][0])):
    num_ = _num[_key[sig]]
    m = u['mesh']
    rear = None
    if u['bom'] in ('keycap', 'spacebar'):          # rev. 0.14: the number goes to the cap's rear face, the top keeps the legend
        m, rear = relief.number_rear(m, num_)
    rot, dims, fits = checks.bed_fit(m, keep_up=u['keep'])
    mm = m.rotate((rot[0], rot[1], 0)).rotate((0, 0, rot[2]))
    b = mm.bounding_box(); mm = mm.translate((-b[0], -b[1], -b[2]))
    # rev. 0.9c: the running number debossed into the top face (or the face on the bed), and the one-body check
    if rear:
        where = rear
    else:
        mm, where = relief.number_part(mm, num_, bottom_only=u['bom'].startswith('case'))   # rev. 0.12: the case's faces stay clean
    # rev. 0.16c: slivers of no volume that a cut along a coinciding face may leave are dropped; a closed cavity (a
    # shell of negative volume) is a fault as a second body is
    _cs = mm.decompose()
    assert not any(c.volume() < -bores.SLIVER for c in _cs), f'{u["names"][0]}: a closed cavity'
    _cs = [c for c in _cs if c.volume() > bores.SLIVER]
    bodies = len(_cs)
    assert bodies == 1, f'{u["names"][0]}: {bodies} bodies'
    mm = _cs[0]
    base = SAFE(u['names'][0].replace(' ', '_'))
    suf = f"_p{u['piece'] + 1}" if u['npcs'] > 1 else ''
    fn = f"{num_}_{SAFE(u['bom'])}__{base}{suf}" + (f"_x{len(u['names'])}" if len(u['names']) > 1 else '') + '.stl'
    V, F = geo.to_arrays(mm)
    trimesh.Trimesh(V, F, process=False).export(os.path.join(out, 'stl', fn))
    fit_rows.append(dict(num=num_, file=fn, bom=u['bom'], qty=len(u['names']), dims=[round(float(d), 1) for d in dims], fits=bool(fits),
                         vol=round(float(u['vol']), 0), mass=round(float(u['vol']) * DENS, 1), first=u['names'][0], names=u['names'],
                         number_on=where, bodies=bodies))
json.dump(fit_rows, open(os.path.join(out, 'printable.json'), 'w'), ensure_ascii=False, indent=1)
relief.numbers_prune()           # rev. 0.16a: the numbers' cache keeps only this build's parts


# rev. 0.16a: the parts cut from stock and the bought ones get STL files too, in their own folders (gen/model/stl_cut,
# gen/model/stl_buy): one file per shape (parts of one shape share it, _xN in the name), in the assembly's orientation
# with the corner at the origin (a shape turned by right angles in another place is the same file), without numbers (they are not printed); the holes of the parts sitting in them are cut
# as in the printed ones. Bought parts are drawn as the model has them (springs as their envelope, screws without
# threads): a reference for the size and the place, not a drawing of the part. The list: stock_parts.json.
import itertools
_ROT24 = [np.array(Pm, float) * np.array(sg, float)[:, None] for Pm in (np.eye(3)[list(q)] for q in itertools.permutations(range(3)))
          for sg in itertools.product((1, -1), repeat=3) if round(np.linalg.det(np.array(Pm) * np.array(sg)[:, None])) == 1]
assert len(_ROT24) == 24


def _sig(V):
    Vn = np.round(V - V.min(0), 2) + 0.0
    return hashlib.md5(Vn[np.lexsort(Vn.T[::-1])].tobytes()).hexdigest()


# rev. 0.16c: one file per shape, whatever the triangulation and however the part is turned in the machine (a pin of a
# comb at another angle, a bracket whose faces another cut split differently): the two surfaces laid on their principal
# axes and matched by a proper rotation only (a left and a right bent rod stay two files), checked point by point
import trimesh as _tm
from scipy.spatial import cKDTree as _KD
SAME_TOL = 0.05                  # mm: farthest a point of one surface may be from the other


def _frame(mesh):
    """the mesh's centre of mass, principal axes (columns, right-handed) and moments"""
    c = mesh.center_mass
    I = mesh.moment_inertia
    w, E = np.linalg.eigh(I)
    if np.linalg.det(E) < 0:
        E[:, 2] = -E[:, 2]
    return c, E, w


def _rotations(w):
    """proper rotations of the principal frame worth trying: the four sign flips; round an axis of symmetry (two equal
    moments) every 2 degrees, too"""
    flips = [np.diag(d) for d in ((1, 1, 1), (1, -1, -1), (-1, 1, -1), (-1, -1, 1))]
    rel = lambda a, b: abs(a - b) / max(abs(a), abs(b), 1e-9)
    out = list(flips)
    for k in range(3):
        i, j = [x for x in range(3) if x != k]
        if rel(w[i], w[j]) < 2e-3:              # axis k unique, the plane (i, j) symmetric: turn round k
            for a in np.radians(np.arange(2.0, 360.0, 2.0)):
                R = np.eye(3)
                R[i, i] = R[j, j] = math.cos(a); R[i, j] = -math.sin(a); R[j, i] = math.sin(a)
                out += [R @ F for F in flips]
    return out


def _same_shape(A, B):
    """A, B: trimesh meshes. True if B is A turned (a proper rotation) and moved, within SAME_TOL"""
    if abs(A.volume - B.volume) > 1e-3 * max(A.volume, 1.0) or abs(A.area - B.area) > 1e-3 * max(A.area, 1.0):
        return False
    ca, Ea, wa = _frame(A)
    cb, Eb, wb = _frame(B)
    if np.abs(wa - wb).max() > 2e-3 * max(np.abs(wa).max(), 1e-9):
        return False
    Pa = (_tm.sample.sample_surface(A, 1500, seed=1)[0] - ca) @ Ea       # A's points in its principal frame
    best, bR = None, None
    kd_b = _KD((_tm.sample.sample_surface(B, 4000, seed=2)[0] - cb) @ Eb)
    for R in _rotations(wa):
        d, _ = kd_b.query(Pa @ R.T, k=1)
        m = float(np.percentile(d, 95))
        if best is None or m < best:
            best, bR = m, R
    if best is None or best > 3.0:
        return False
    # exact: A's points against B's surface, B's against A's, in the best pose
    Bt = _tm.Trimesh(((np.asarray(B.vertices) - cb) @ Eb) @ bR, B.faces, process=False)
    At = _tm.Trimesh((np.asarray(A.vertices) - ca) @ Ea, A.faces, process=False)
    _, d1, _ = _tm.proximity.closest_point(Bt, Pa)
    pb = (_tm.sample.sample_surface(B, 1500, seed=3)[0] - cb) @ Eb @ bR
    _, d2, _ = _tm.proximity.closest_point(At, pb)
    return max(float(d1.max()), float(d2.max())) <= SAME_TOL


FAST_NAME = __import__('re').compile(r'^(screw|grub|insert|nut|T-nut|washer|bracket) (M\d|ST|2\.2)')   # fasteners.py, feet.py (not the code's set screws of the keys)


def _export_kind(kind, sub, pick=lambda p: True):
    progress.note(f'Экспорт STL · {kind} → {sub}')
    d = os.path.join(out, sub)
    os.makedirs(d, exist_ok=True)
    for _f in os.listdir(d):
        os.remove(os.path.join(d, _f))
    groups = {}                                   # (bom, volume) -> [shape dicts]
    for p in stl_parts:
        if p.kind != kind or p.bom is None or p.mesh.is_empty() or not pick(p):
            continue
        V, F = geo.to_arrays(p.mesh)
        T = _tm.Trimesh(V, F, process=False)
        key = (p.bom, round(float(T.volume), 0))
        L = groups.setdefault(key, [])
        sig = min(_sig(V @ R.T) for R in _ROT24)     # the same shape turned by right angles: exact, cheap
        for u in L:
            if u['sig'] == sig or _same_shape(u['tm'], T):
                u['names'].append(p.name)
                break
        else:
            L.append(dict(bom=p.bom, mesh=p.mesh, tm=T, sig=sig, names=[p.name], mat=p.mat, note=p.note, vol=p.mesh.volume()))
    rows, used = [], set()
    for u in sorted((u for L in groups.values() for u in L), key=lambda u: (u['bom'], u['names'][0])):
        b = u['mesh'].bounding_box()
        mm = u['mesh'].translate((-b[0], -b[1], -b[2]))
        fn = f"{SAFE(u['bom'])}__{SAFE(u['names'][0].replace(' ', '_'))}" + (f"_x{len(u['names'])}" if len(u['names']) > 1 else '')
        k = 2
        while fn in used:
            fn = f"{fn}_{k}"; k += 1
        used.add(fn)
        # rev. 0.16b: a part cut from stock is one piece too (the lock comb's slots had cut it into 47 teeth); a bought
        # one may be a set (two guide rods, the ring's dowels)
        if kind == 'cut':
            _cs = [c for c in mm.decompose() if abs(c.volume()) > bores.SLIVER]
            assert not any(c.volume() < 0 for c in _cs), f"{u['names'][0]}: a closed cavity"
            _nb = len(_cs)
            assert _nb == 1, f"{u['names'][0]}: {_nb} bodies"
            mm = _cs[0]
        V, F = geo.to_arrays(mm)
        trimesh.Trimesh(V, F, process=False).export(os.path.join(d, fn + '.stl'))
        rows.append(dict(file=fn + '.stl', bom=u['bom'], qty=len(u['names']), names=u['names'], mat=u['mat'], note=u['note'],
                         dims=[round(float(b[3] - b[0]), 1), round(float(b[4] - b[1]), 1), round(float(b[5] - b[2]), 1)]))
    return rows
# rev. 0.16c: the fasteners (screws, inserts, nuts, T-nuts, washers, angle brackets, set screws of fasteners.py and
# feet.py) in a folder of their own, gen/model/stl_fast; the other bought parts stay in stl_buy
stock = dict(cut=_export_kind('cut', 'stl_cut'), buy=_export_kind('buy', 'stl_buy', lambda p: not FAST_NAME.match(p.name)),
             fast=_export_kind('buy', 'stl_fast', lambda p: bool(FAST_NAME.match(p.name))))
json.dump(stock, open(os.path.join(out, 'stock_parts.json'), 'w'), ensure_ascii=False, indent=1)
print('stl of stock parts: cut', len(stock['cut']), 'buy', len(stock['buy']), 'fasteners', len(stock['fast']))
# rev. 0.12a: the device is a decal (data/device/*.svg), not parts: no colour files
import shutil
shutil.rmtree(os.path.join(out, 'stl', 'device'), ignore_errors=True)
# rev. 0.9c: assembly sheets and the table of part numbers
import assembly
FONT_B = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'fonts', 'PT_Sans-Web-Bold.ttf')
progress.note("Подготовка сборочных листов и таблицы номеров")
asm = assembly.sheets(view_parts, fit_rows, os.path.join(out, 'renders'), FONT_B, progress=progress)
json.dump(asm, open(os.path.join(out, 'assembly.json'), 'w'), ensure_ascii=False, indent=1)
grp_of = {p.name: p.group for p in parts}
TT = lambda t: t.replace('_', '\\_').replace('&', '\\&').replace('#', '\\#')
with open(paths.tex('tab_part_numbers.tex'), 'w') as f_:
    for r in fit_rows:
        where = {'top': 'сверху', 'bottom': 'снизу', 'rear': 'сзади', None: '—'}[r['number_on']]
        g_ = assembly.TITLES.get(grp_of.get(r['first'], ''), '')
        f_.write(f"{r['num']} & \\texttt{{\\footnotesize {TT(r['first'])}}} & {r['qty']} & {g_} & {where} \\\\\n")
print('assembly sheets', len(asm), round(time.time() - t0))
print('stl written', round(time.time() - t0))

# ------------------------------------------------------------------ GLB of the assembly
parts = view_parts          # rev. 0.15: from here on (the assembly, the pictures at rest) with the holes cut
progress.note("Экспорт сборочной модели GLB")
scene = trimesh.Scene()
for p in parts:
    V, F = geo.to_arrays(p.mesh)
    if len(F) == 0:
        continue
    tm = trimesh.Trimesh(V / 1000.0, F, process=False)
    tm.visual = trimesh.visual.ColorVisuals(tm, face_colors=np.tile(np.r_[p.color, 255], (len(F), 1)).astype(np.uint8))
    scene.add_geometry(tm, node_name=p.name, geom_name=p.name)
scene.export(os.path.join(out, 'tpm2_assembly.glb'))

# ------------------------------------------------------------------ pictures
def objs(ps, clip=None, hide=(), case=False):
    res = []
    if case and any(p.name == 'case device relief' for p in ps):      # rev. 0.14: the relief, painted as the decal
        import case as CASE
        for k, (V, F, col) in enumerate(CASE.relief_painted()):
            res.append((V, F, col, 100000 + k))
        ps = [p for p in ps if p.name != 'case device relief']
    for i, p in enumerate(ps):
        if any(h == p.group or p.name.startswith(h) for h in hide):
            continue
        if p.group == 'case' and not case:          # rev. 0.12: the mechanism's pictures are drawn without the case
            continue
        m = p.mesh
        if clip is not None:
            m = m ^ clip
            if m.is_empty():
                continue
        V, F = geo.to_arrays(m)
        res.append((V, F, p.color, i))
    return res


def save(img, name, crop=False):
    if crop:                                   # trim the white margins around a detail view
        import PIL.ImageOps
        img = PIL.ImageOps.expand(img.crop(PIL.ImageOps.invert(img.convert('L')).getbbox()), 24, 'white')
    img.save(os.path.join(out, 'renders', name + '.png'))
    progress.note(f'Сохранён рендер {name}.png')


progress.note("Рендеры модели, разрезов и узлов")
views = {}
img, _ = render.render(objs(parts), ((-560, -760, 640), (0, -140, 120)), W=2000, H=1500); save(img, 'iso_front')
img, _ = render.render(objs(parts), ((640, 680, 600), (0, -80, 130)), W=2000, H=1500); save(img, 'iso_back')
half = geo.box(-14, 0, -500, 300, -10, 500)
img, _ = render.render(objs(parts, clip=half), ((900, 0, 170), (0, -130, 170)), W=2200, H=1100, light=(0.6, -0.3, 0.8))
save(img, 'section_x0')
sel = PT.build(PT.State(pos=9.0, row=6.0, detent=1.0))
HIDE_UNIT = ('carriage', 'paper', 'keys', 'plates', 'bails', 'sectors', 'ribbon', 'frame', 'esc', 'hammer', 'U-frame arm', 'MGN12H',
             'levers', 'drive', 'select')
img, _ = render.render(objs(sel, hide=HIDE_UNIT), ((380, 300, 420), (20, -50, 150)), W=1800, H=1400); save(img, 'print_unit')
img, _ = render.render(objs(sel, hide=HIDE_UNIT + ('shuttle', 'type block', 'guide rod', 'shuttle bushing')),
                       ((250, 120, 300), (40, -40, 112)), W=1800, H=1200); save(img, 'unit_top')
drv = [p for p in parts if p.group in ('drive', 'select', 'sectors') or p.name.startswith(('frame side +1', 'beam'))]
img, _ = render.render(objs(drv), ((560, -520, 380), (150, -140, 40)), W=2000, H=1400); save(img, 'drive')
img, _ = render.render(objs(parts, hide=('uframe', 'shuttle', 'hammer', 'carriage', 'paper', 'ribbon', 'esc', 'keys', 'frame', 'drive')),
                       ((-300, -560, -260), (0, -280, 40)), W=1800, H=1200, light=(0.3, -0.5, -0.8)); save(img, 'code_under')
sh = [p for p in parts if p.group == 'shuttle' and ('type block' in p.name or p.name == 'shuttle')]
img, _ = render.render(objs(sh), ((180, 260, 330), (0, -60, 225)), W=1600, H=1500); save(img, 'shuttle')
# rev. 0.8: pictures of the links worked out
mid = PT.State(pos=8.0, row=5.0, bits=('r8', 'l1', 'l4'), cycle=90.0, detent=0.0)
HIDE_SEL = ('carriage', 'paper', 'keys', 'plates', 'bails', 'sectors', 'ribbon', 'frame', 'esc', 'hammer', 'levers', 'shuttle',
            'type block', 'shaft', 'guide rod', 'shuttle bushing', 'U-frame arm', 'select', 'drive')
img, _ = render.render(objs(PT.build(mid), hide=HIDE_SEL), ((0, -150, 420), (0, -10, 110)), W=2200, H=1300, light=(0.2, -0.4, 0.9))
save(img, 'select_unit')
fr = PT.build(PT.State(frames={'R': 16.0, 'W': 6.0, 'B': 4.0, 'C': 2.0}))
FR_KEEP = ('bails', 'sectors', 'levers')
img, _ = render.render(objs([p for p in fr if p.group in ('bails', 'sectors')], clip=geo.box(60, 200, -420, -150, -20, 120)),
                       ((520, -700, 260), (140, -300, 40)), W=2000, H=1400); save(img, 'frames')
rd = PT.build(PT.State(row=5.0, detent=1.0, bits=('l1', 'l4')))
img, _ = render.render(objs([p for p in rd if p.name.startswith(('lift fork', 'row detent', 'lift collar', 'lift push', 'lift bellcrank'))]),
                       ((-60, -330, 260), (-110, -70, 140)), W=1600, H=1200); save(img, 'row_detent')
hm = PT.build(PT.State(cock=1.0))
img, _ = render.render(objs([p for p in hm if p.name.startswith(('hammer', 'U-frame arm'))]),
                       ((180, 220, 300), (0, 60, 180)), W=1400, H=1300); save(img, 'hammer_cock')
lk = PT.build(PT.State(lock=1.0, pressed={14: 1.0}))
from PIL import Image
lps = [p for p in lk if p.name.startswith(('lever ', 'lock', 'ball race'))]
ims = []
for x in (PT.lever_x(14), PT.lever_x(15)):   # section through the pressed lever and its neighbour
    im, _ = render.render(objs(lps, clip=geo.box(x - 1.6, x + 1.6, -235, -160, 20, 75)), ((x - 400, -197, 48), (x, -197, 48)),
                          W=900, H=700, scale=9)
    ims.append(im)
img = Image.new('RGB', (1820, 700), 'white'); img.paste(ims[0], (0, 0)); img.paste(ims[1], (920, 0))
import PIL.ImageOps
img = img.crop(PIL.ImageOps.invert(img.convert('L')).getbbox()); img = PIL.ImageOps.expand(img, 20, 'white')
save(img, 'lock')
# rev. 0.8b: stops of the print unit (a mark below the line, memory c = 4) and the O link
st_m = PT.State(slide_u=12.0, frames={'O': 16.0, 'N': 16.0}, mem={'C': 4.0, 'B': 6.0})
pm = PT.build(st_m)
keep = ('stop', 'memory sleeve', 'memory sector', 'memory trip hub', 'memory pawls', 'sector axis', 'sector bracket', 'bail N', 'bail C', 'bail B', 'zero stop', 'slide return', 'U-frame base')
img, _ = render.render(objs([p for p in pm if p.name.startswith(keep)], clip=geo.box(125, 180, -345, -130, 30, 115)),
                       ((420, -560, 330), (150, -250, 75)), W=2000, H=1500)
save(img, 'stops', crop=True)
img, _ = render.render(objs([p for p in pm if p.name.startswith(('O ', 'W follower axis', 'bail O', 'lock bail guide -1', 'U-frame base'))],
                            clip=geo.box(-160, -100, -345, -150, 10, 112)), ((-560, -560, 300), (-125, -250, 60)), W=2000, H=1500)
save(img, 'olink', crop=True)
# rev. 0.15: the H block -- sector H by a letter of height 10 under a tehta (bracket hidden), and the shift rocker
st_h = PT.State(slide_u=P.MARK_REF_U + 4, frames={'O': 16.0}, mem={'H': 10.0, 'B': 4.0})
ph = PT.build(st_h)
_loc = [p for p in ph if p.group == 'height' and p.name != 'H bracket' and p.mesh.bounding_box()[0] > -230 and p.mesh.bounding_box()[3] < -170]
img, _ = render.render(objs(_loc), ((300, -100, 500), (-205, -300, 95)), W=2000, H=1600)
save(img, 'hblock', crop=True)
_rb = next(p for p in ph if p.name == 'shift rocker').mesh.bounding_box()
_c = tuple((_rb[k] + _rb[k + 3]) / 2 for k in range(3))
img, _ = render.render(objs([p for p in ph if p.name.startswith(('shift', 'feed roller'))],
                            clip=geo.box(_c[0] - 15, _c[0] + 25, _c[1] - 45, _c[1] + 45, _c[2] - 45, _c[2] + 45)),
                       ((_c[0] + 500, _c[1] - 300, _c[2] + 150), _c), W=1800, H=1500)
save(img, 'hrocker', crop=True)
# rev. 0.9c: the escapement, at rest and at back-a-letter (w = 8)
import escape as ESCM
_T = 5.053 * math.radians(6.0); _c0 = P.CAR_X_START - 60 * _T
for _nm, _st, _eye in (('escapement', PT.State(car=_c0, esc_mem=8), ((-70, 40, 150), (0, 116, 70))),
                       ('escapement_back', PT.State(car=_c0 + 5.053 * math.radians(6 * 8 + ESCM.M_PLAY), pressed={47: 1.0}, esc_mem=8),
                        ((-60, 20, 10), (0, 116, 66)))):
    _ps = [p for p in PT.build(_st) if p.group == 'esc' and p.name not in ('escapement bracket', 'rocker bracket') and
           'rocker' not in p.name and 'link' not in p.name]
    img, _ = render.render(objs(_ps), _eye, W=1600, H=1300)
    save(img, _nm, crop=True)
# what the typist sees: before (rev. 0.7 rest: shuttle mid-way, ribbon at the line) and after
EYE = ((0.0, -720.0, 460.0), (0.0, 0.0, P.ZP + 20))
line = []
for k in range(5):
    V, F = geo.to_arrays(geo.box(-150, 24, -0.6, -0.4, P.ZP - 0.5 + k * 1.6 * P.EM, P.ZP + 0.5 + k * 1.6 * P.EM))
    line.append((V, F, (220, 30, 30), 9000 + k))
for name, st in (('view_before', PT.State(row=P.HOME_ROW, ribbon=1.0, car=P.CAR_X_START - 150)), ('view_after', PT.State(car=P.CAR_X_START - 150))):
    img, _ = render.render(objs(PT.build(st)) + line, EYE, W=2800, H=2000, persp=18)
    w, h = img.size
    save(img.crop((int(w * 0.28), int(h * 0.08), int(w * 0.74), int(h * 0.47))), name)
# rev. 0.12: the case
img, _ = render.render(objs(parts, case=True), ((-560, -760, 640), (0, -140, 120)), W=2000, H=1500); save(img, 'case_iso_front')
img, _ = render.render(objs(parts, case=True), ((640, 680, 600), (0, -80, 130)), W=2000, H=1500); save(img, 'case_iso_back')
img, _ = render.render(objs(parts, case=True), ((0.0, -720.0, 460.0), (0, -150, 140)), W=2000, H=1400, persp=30); save(img, 'case_typist')
_cp = [p for p in parts if p.group == 'case' and (p.name.startswith(('case keyboard deck', 'case tower', 'case top tower', 'case device', 'case star grille'))
                                                    or p.name.startswith('cap ') or p.name.startswith('stem '))]
img, _ = render.render(objs([p for p in parts if p.group == 'case' and p.name.startswith('case keyboard deck')], case=True),   # rev. 0.17: the fascia is the deck's
                       ((0, -420, 160), (0, -236, 107)), W=2400, H=700, light=(-0.2, -0.8, 0.5)); save(img, 'case_fascia', crop=True)
img, _ = render.render(objs([p for p in parts if p.name == 'case device relief'], case=True), ((-201, -300.5, 600), (-201, -300.5, 140), (0, 1, 0)),
                       W=1400, H=1400, light=(-0.3, 0.3, 0.9)); save(img, 'case_device', crop=True)
# rev. 0.14: the relief at a slant, to show it is a relief
img, _ = render.render(objs([p for p in parts if p.name == 'case device relief' or p.name.startswith('case top tower -1')], case=True),
                       ((-201, -420, 300), (-201, -300.5, 140)), W=1400, H=1000, light=(-0.4, -0.5, 0.8)); save(img, 'case_device_slant', crop=True)
print('renders', round(time.time() - t0))

# ------------------------------------------------------------------ numbers for the document
num = dict(parts=len(parts), unique_print=len(uniq), rest_interferences=len(rest_int), contacts=len(cont),
           contacts_failed=sum(1 for r in cont if not r['ok']), strike=len(strk), strike_failed=sum(1 for r in strk if not r['ok']),
           numbered=sum(1 for r in fit_rows if r['number_on']),
           numbered_top=sum(1 for r in fit_rows if r['number_on'] == 'top'),
           numbered_rear=sum(1 for r in fit_rows if r['number_on'] == 'rear'),
           scen={k: len(v) for k, v in scen.items()}, nstates=nstates,
           footprint=[2 * P.FRAME_X, P.FRAME_Y1 - P.FRAME_Y0],
           height=round(max(p.mesh.bounding_box()[5] for p in parts), 1),
           extent=[[round(float(min(p.mesh.bounding_box()[i] for p in parts)), 1) for i in range(3)],
                   [round(float(max(p.mesh.bounding_box()[i + 3] for p in parts)), 1) for i in range(3)]],
           case_parts=sum(1 for p in parts if p.group == 'case' and p.kind == 'print'),
           case_inlays=sum(1 for p in parts if p.group == 'case' and p.kind == 'inlay'),
           case_mass_g=round(sum(p.mesh.volume() for p in parts if p.group == 'case') * DENS, 0),
           case_extent=[[round(float(min(p.mesh.bounding_box()[i] for p in parts if p.group == 'case')), 1) for i in range(3)],
                        [round(float(max(p.mesh.bounding_box()[i + 3] for p in parts if p.group == 'case')), 1) for i in range(3)]],
           device_colours=len(__import__('case').decal_meshes()), inscription=__import__('case').info(),
           print_mass_g=round(sum(b['vol'] for b in bom.values() if b['kind'] == 'print') * DENS, 0),
           not_fit=[r['file'] for r in fit_rows if not r['fits']])
# rev. 0.16b: the fasteners built (fasteners.py)
import fasteners as _FS
_F = _FS.load()
_fp = [p for p in parts if p.name.startswith(_FS.PREFIX) and not p.name.startswith('case seam plate')]
num['fast'] = dict(entries=len(_F.get('fasteners', [])), parts=len(_fp),
                   screws=sum(1 for p in _fp if p.name.startswith('screw')), inserts=sum(1 for p in _fp if p.name.startswith('insert')),
                   tnuts=sum(1 for p in _fp if p.name.startswith('T-nut')), nuts=sum(1 for p in _fp if p.name.startswith('nut')),
                   brackets=sum(1 for p in _fp if p.name.startswith('bracket')), grubs=sum(1 for p in _fp if p.name.startswith('grub')),
                   plates=len(_F.get('plates', [])), ears=sum(len(e.get('ears', [])) for e in _F.get('fasteners', [])),
                   pressed=len(_F.get('pressed', [])), redundant=len(_F.get('redundant', [])), fails=len(_F.get('fails', [])))
# rev. 0.16c: the table of the joints with no room is written by tables.py (with what is proposed for each)
json.dump(dict(numbers=num, bom=list(bom.values()), rest=rest_int, scen=scen), open(os.path.join(out, 'model.json'), 'w'),
          ensure_ascii=False, indent=1)
print(json.dumps(num, ensure_ascii=False, indent=1))
progress.note(f"Готово · отчёт {os.path.join(out, 'model.json')}")
