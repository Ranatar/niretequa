"""rev. 0.21: the bought and turned metal parts as STEP, their round faces real cylinders and cones (OpenCascade), not the
facets of the model's meshes. First stage: shafts, axles, rods, pins, tubes, rings, screws, set screws, inserts, washers -- the
bodies of revolution. Second stage: the printed parts and what is left here (printed.py).

How: a mesh body is taken apart along its axis (tried: x, y, z, its axes of inertia). A half-plane through the axis cuts its
profile (r, z); a radius cut across a facet is put back on the polygon's vertex (the model draws a circle of radius r as a
polygon inscribed in it). The profile turned about the axis is the solid. The drive in a screw's head (a slot, a hex socket) is
cut in by fasteners.SLOT / HEXS. Nothing is taken on trust: every vertex of the mesh must lie on the solid's surface (TOL), and
the solid's volume over the mesh's must be what inscribed polygons lose. What does not pass is listed, not written.

    python3 tools/step/stepout.py [OUT_DIR]      -> OUT_DIR/parts/<bom>.step (one per shape, axis on z), OUT_DIR/hardware.step
                                                     (all of them in place, by name), OUT_DIR/step.json (what was written and why not)"""
import sys, os, json, math, re, collections
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
import numpy as np
import parts as PT, geo, fasteners as F

from OCP.gp import gp_Pnt, gp_Ax1, gp_Dir, gp_Trsf, gp_Vec, gp_GTrsf
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeVertex
from OCP.BRepPrimAPI import BRepPrimAPI_MakeRevol, BRepPrimAPI_MakePrism
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
from OCP.TopoDS import TopoDS, TopoDS_Compound
from OCP.TopLoc import TopLoc_Location
from OCP.BRep import BRep_Builder
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain

TOL = 0.004                    # mm: a vertex of the mesh off the solid's surface
TOL_CROSS = 0.03               # the same on screws, where the polygons of the head and the shank cross
FLAT = ('spring', 'MGN', 'tape', 'cord', 'chain', 'corner', 'tnut', 'nut', 'sheath', 'bowden_housing', 'strip', 'gear', 'pinion', 'sprocket', 'bar', 'bail',
        'cam_', 'comb_plate', 'uframe', '2020', 'leaf', 'noodle')          # not turned: not even tried


def frame(a):
    a = a / np.linalg.norm(a); k = int(np.argmin(abs(a))); e = np.eye(3)[k]
    u = np.cross(e, a); u /= np.linalg.norm(u)
    return np.array([u, np.cross(a, u), a])                # rows: the local axes, z along a


def verts(m):
    M = m.to_mesh(); return np.asarray(M.vert_properties)[:, :3].astype(float), np.asarray(M.tri_verts)


def axes(V, T):
    """candidate axes (direction, point) of a body"""
    a, b, c = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
    v = np.einsum('ij,ij->i', a, np.cross(b, c)) / 6; vol = v.sum(); com = (v[:, None] * (a + b + c) / 4).sum(0) / vol
    A, B, C_ = a - com, b - com, c - com; S = A + B + C_
    cov = sum((v[:, None, None] * np.einsum('ij,ik->ijk', X, X)) for X in (A, B, C_, S)).sum(0) / 20
    w, E = np.linalg.eigh(cov)
    out = [np.eye(3)[k] for k in (2, 0, 1)] + [E[:, k] for k in (2, 0, 1)]
    return out, com, vol


def profile(m, d, com):
    """the profile polygon [(r, z)] of a body of revolution about d through com, or None"""
    R = frame(d); V, T = verts(m); L = (V - com) @ R.T
    r = np.hypot(L[:, 0], L[:, 1]); z = L[:, 2]
    # rings of vertices: (z, r) grouped
    key = np.round(np.c_[r, z] / 0.002).astype(int)
    rings = collections.defaultdict(list)
    for k, (r_, z_) in zip(map(tuple, key), np.c_[r, z]):
        rings[k].append((r_, z_))
    ring = np.array([np.mean(q, 0) for q in rings.values()])
    # section by the half-plane at an angle that meets no vertex
    best = None
    for ang in (0.3711, 1.1937, 2.4513):
        c, s = math.cos(ang), math.sin(ang)
        # turn so that the half-plane's normal is z: x' = radial, y' = axial
        Q = np.array([[c, s, 0], [0, 0, 1], [s, -c, 0]]) @ R
        t = m.transform(np.hstack([Q, (-(Q @ com))[:, None]]).tolist())
        polys = [np.array(p) for p in t.slice(0.0).simplify(1e-4).to_polygons()]
        # the half r >= 0
        from shapely.geometry import Polygon, box as sbox
        sh = None
        for p in polys:
            q = Polygon(p)
            sh = q if sh is None else sh.symmetric_difference(q)
        if sh is None:
            return None
        half = sh.intersection(sbox(0, -1e4, 1e4, 1e4)).simplify(1e-4)
        if half.geom_type != 'Polygon' or half.is_empty or len(half.interiors):
            return None
        pts = np.array(half.exterior.coords)[:-1]
        out = []
        for x, y in pts:
            if x < 1e-3:
                out.append((0.0, y)); continue
            # the ring the facet belongs to: its radius is x .. x / cos(pi / 8), the smallest such
            c_ = ring[(abs(ring[:, 1] - y) < 0.006) & (ring[:, 0] > x - 0.003) & (ring[:, 0] < x / math.cos(math.pi / 8) + 0.003)]
            if len(c_) == 0:
                return None
            k = np.argmin(c_[:, 0]); out.append((float(c_[k, 0]), float(c_[k, 1])))
        if best is not None and (len(best) != len(out) or not same(best, out)):
            return None
        best = best or out
    return best


def same(a, b):
    a, b = np.array(a), np.array(b)
    return any(np.abs(np.roll(b, k, 0) - a).max() < 0.004 for k in range(len(a)))


def clean(P):
    """radii and heights to the nearest 0.001; repeated and straight-through points out"""
    q = [(round(r, 3), round(z, 3)) for r, z in P]
    out = [p for i, p in enumerate(q) if p != q[i - 1]]
    k = 0
    while k < len(out) and len(out) > 3:
        a, b, c = np.array(out[k - 1]), np.array(out[k]), np.array(out[(k + 1) % len(out)])
        u, v = b - a, c - b
        if abs(u[0] * v[1] - u[1] * v[0]) < 1e-6:
            out.pop(k); k = 0
        else:
            k += 1
    return out


def solid(P):
    mk = BRepBuilderAPI_MakePolygon()
    for r, z in P:
        mk.Add(gp_Pnt(r, 0.0, z))
    mk.Close()
    f = BRepBuilderAPI_MakeFace(mk.Wire(), True).Face()
    return BRepPrimAPI_MakeRevol(f, gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 2 * math.pi, True).Shape()


def prism(poly, z0, z1):
    mk = BRepBuilderAPI_MakePolygon()
    for x, y in poly:
        mk.Add(gp_Pnt(float(x), float(y), z0))
    mk.Close()
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(mk.Wire(), True).Face(), gp_Vec(0, 0, z1 - z0)).Shape()


def volume(s):
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(s, g); return abs(g.Mass())


def off(s, pts):
    """the largest distance of points from the solid's surface"""
    e = TopExp_Explorer(s, TopAbs_FACE); faces = []
    while e.More():
        faces.append(e.Current()); e.Next()
    b = TopoDS_Compound(); B = BRep_Builder(); B.MakeCompound(b)
    for f in faces:
        B.Add(b, f)
    w = 0.0
    for p in pts:
        w = max(w, BRepExtrema_DistShapeShape(BRepBuilderAPI_MakeVertex(gp_Pnt(*map(float, p))).Vertex(), b).Value())
    return w


def surfaces(s):
    e = TopExp_Explorer(s, TopAbs_FACE); c = collections.Counter()
    while e.More():
        c[str(BRepAdaptor_Surface(TopoDS.Face(e.Current())).GetType()).split('_')[-1]] += 1; e.Next()
    return dict(c)


def canon(P):
    """the profile with its lowest end at z 0, in the one of its two directions that comes first; (profile, flipped, z shift)"""
    def go(Q):
        z0 = min(z for _, z in Q); Q = [(r, round(z - z0, 3) + 0.0) for r, z in Q]
        if sum(Q[i][0] * Q[(i + 1) % len(Q)][1] - Q[(i + 1) % len(Q)][0] * Q[i][1] for i in range(len(Q))) < 0:
            Q = Q[::-1]
        k = min(range(len(Q)), key=lambda i: Q[i:] + Q[:i]); return tuple(Q[k:] + Q[:k]), z0
    a, za = go(P); b, zb = go([(r, -z) for r, z in P])
    return (a, False, za) if a <= b else (b, True, zb)


def on_profile(q, P):
    """the largest distance of points (r, z) from the profile's sides"""
    w = np.full(len(q), 1e9)
    for a, b in zip(P, P[1:] + P[:1]):
        if a[0] == 0 and b[0] == 0:
            continue
        a, b = np.array(a), np.array(b); u = b - a; t = np.clip((q - a) @ u / (u @ u), 0, 1)
        w = np.minimum(w, np.hypot(*(q - a - t[:, None] * u).T))
    return w.max()


def screw_profile(bom):
    """a screw by its name (fasteners.screw_mesh): its head and its shank are polygons of 24 and 16 sides, and where the
    countersunk head's cone ends on the shank the two cross: no half-plane finds one profile there"""
    g = re.fullmatch(r'screw(PT|ST)?(M?[0-9.]+)x([0-9.]+)(csk)?', bom)
    if not g:
        return None
    S = F.SIZE['ST2.2' if g[1] == 'ST' else g[2]]; r, R, L = S['d'] / 2, S['dk'] / 2, float(g[3]); c = (0.8 if g[1] == 'PT' else 1.0) * r
    if not g[4]:
        return clean([(0.0, -S['k']), (R, -S['k']), (R, 0.0), (c, 0.0), (c, L), (0.0, L)])
    return clean([(0.0, 0.0), (R, 0.0), (r, R - r), (c, R - r), (c, L), (0.0, L)])


def drive_depth(bom):
    g = re.match(r'(screw|grub)(PT|ST)?(M?[0-9.]+)x', bom); size = 'ST2.2' if g[2] == 'ST' else g[3]; csk = bom.endswith('csk')
    if g[1] == 'grub' or size in ('M4', 'M5'):
        return F.HEXS[(size, 'grub' if g[1] == 'grub' else csk)][1]
    return F.SLOT[size][2 if csk else 1]


def turned(m, plain, given=None, bom=''):
    """one body: (key, solid in its own frame, R, o, report) or (None, why)"""
    V, T = verts(plain)
    cand, com, vol = axes(V, T)
    for d in cand:
        if given is not None:
            P = None
            for s_ in (1, -1):
                L = (V - com) @ frame(s_ * d).T; q = np.c_[np.hypot(L[:, 0], L[:, 1]), L[:, 2] - L[:, 2].min()]
                z0 = L[:, 2].min() - min(z for _, z in given); q[:, 1] = L[:, 2] - z0
                if on_profile(q, given) < TOL_CROSS:
                    P = [(r, z + z0) for r, z in given]; d = s_ * d; break
        else:
            P = profile(plain, d, com)
        if P is None:
            continue
        P, flip, z0 = canon(clean(P)); R = frame(d)
        if flip:
            R = np.diag([1.0, -1.0, -1.0]) @ R
        o = com + z0 * R[2]
        rec = plain - m if plain is not m else None
        key = [P]; cut = None
        if rec is not None and rec.volume() > 1e-3:
            W, _ = verts(rec); L = (W - o) @ R.T; H = max(z for _, z in P); up = abs(L[:, 2].max() - H) < 0.02
            za, zb = L[:, 2].min(), L[:, 2].max(); at = zb - 0.2 if up else za + 0.2
            Q = np.c_[R, -R @ o]
            sec = [np.array(p) for p in rec.transform(Q.tolist()).slice(at).simplify(1e-3).to_polygons()]
            if not sec:
                return None
            pt = np.vstack(sec); rr = np.hypot(*pt.T)
            if len(pt) == 6 and np.ptp(rr) < 0.01:
                kind, poly = 'hex', pt; size = round(float(rr.mean()), 3)
            else:                                    # a slot across the head: its two straight sides
                h = np.vstack([pt, pt[:1]]); e = np.diff(h, axis=0); ln = np.hypot(*e.T); u = e[ln.argmax()] / ln.max(); v = np.array([-u[1], u[0]])
                w = np.abs(pt @ v).max(); size = round(float(w), 3)
                kind = 'slot'; a = rr.max() + 0.5; poly = np.array([a * u + w * v, -a * u + w * v, -a * u - w * v, a * u - w * v])
            depth = drive_depth(bom)              # the skins the subtraction leaves on a cone make its box deeper than the drive
            za, zb = (H - depth, H) if up else (0.0, depth)
            lo, hi = (za, H + 0.5) if up else (-0.5, zb)
            # turned about the axis so that the drive stands the same way in every screw of the kind
            t = math.atan2(poly[0][1], poly[0][0]) if kind == 'hex' else math.atan2(u[1], u[0])
            Z = np.array([[math.cos(t), math.sin(t), 0], [-math.sin(t), math.cos(t), 0], [0, 0, 1]])
            R = Z @ R; poly = poly @ Z[:2, :2].T
            cut = (poly, lo, hi); key.append((kind, size, round(float(za if up else zb), 3), bool(up)))
        key = json.dumps(key)
        return key, P, cut, R, o
    return None


def make(P, cut):
    s = solid(P)
    if cut is not None:
        s = BRepAlgoAPI_Cut(s, prism(*cut)).Shape()
        u = ShapeUpgrade_UnifySameDomain(s, True, True, False); u.Build(); s = u.Shape()
    e = TopExp_Explorer(s, TopAbs_SOLID); n = []
    while e.More():
        n.append(e.Current()); e.Next()
    return n[0] if len(n) == 1 else None


def trsf(R, o):
    t = gp_Trsf(); A = R.T
    t.SetValues(*[float(x) for i in range(3) for x in (*A[i], o[i])])
    return t


def main():
    from tpm_progress import Console
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFDoc import XCAFDoc_DocumentTool
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.XCAFApp import XCAFApp_Application
    from OCP.Interface import Interface_Static
    from OCP.Message import Message
    ms = Message.DefaultMessenger_s() if hasattr(Message, 'DefaultMessenger_s') else Message.DefaultMessenger()
    for x in list(ms.Printers()):
        ms.RemovePrinter(x)
    pr = Console('STEP')
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(paths.ROOT, 'gen', 'step')
    os.makedirs(os.path.join(out, 'parts'), exist_ok=True)
    for f in os.listdir(os.path.join(out, 'parts')):
        os.remove(os.path.join(out, 'parts', f))
    ps = [p for p in PT.build(PT.State()) if p.kind in ('buy', 'cut') and p.bom and p.mat not in ('СВМПЭ', 'войлок')]
    shapes, placed, left = {}, [], collections.defaultdict(list)
    for n, p in enumerate(ps):
        pr.count('Детали', n + 1, len(ps), p.name, every=50)
        if p.bom.startswith(FLAT) or any(k in p.bom for k in ('spring', 'gear')):
            left[p.bom].append((p.name, 'не тело вращения')); continue
        plain = p.cut if p.bom.startswith(('screw', 'grub')) and getattr(p, 'cut', None) is not None else p.mesh
        B, C = p.mesh.decompose(), plain.decompose()
        got = [turned(b, c, screw_profile(p.bom), p.bom) for b, c in zip(B, C)] if len(B) == len(C) else [None]
        if any(g is None for g in got):
            left[p.bom].append((p.name, 'не тело вращения')); continue
        for k, (key, P, cut, R, o) in enumerate(got):
            if key not in shapes:
                s = make(P, cut)
                if s is None:
                    left[p.bom].append((p.name, f'вышло не одно тело: {cut and (np.round(cut[0], 2).tolist(), cut[1:])}')); continue
                V, _ = verts(B[k]); L = (V - o) @ R.T
                shapes[key] = dict(solid=s, L=round(max(z for _, z in P), 3), D=round(2 * max(q for q, _ in P), 3), bom=p.bom, n=0, surf=surfaces(s), vol=volume(s), mesh=B[k].volume(), off=off(s, L[:: max(1, len(L) // 400)]),
                                   valid=BRepCheck_Analyzer(s).IsValid(), first=p.name, body=k, bodies=len(got))
            shapes[key]['n'] += 1
            placed.append((p.name if len(got) == 1 else f'{p.name} · {k + 1}', key, R, o, p.group, [int(x) for x in p.color[:3]]))
    bad = {k for k, s in shapes.items() if not s['valid'] or s['off'] > (TOL_CROSS if s['bom'].startswith('screw') else TOL) or not 0.97 <= s['vol'] / s['mesh'] < 1.30}
    for k in bad:
        s = shapes[k]; left[s['bom']].append((s['first'], f"не сошлось: {s['off']:.4f} мм, объём {s['vol'] / s['mesh']:.4f}"))
    Interface_Static.SetCVal_s('write.step.schema', 'AP214IS'); Interface_Static.SetCVal_s('write.step.unit', 'MM')
    used = collections.Counter(); rows = []
    doc = TDocStd_Document(TCollection_ExtendedString('MDTV-XCAF')); XCAFApp_Application.GetApplication_s().InitDocument(doc)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    root = tool.NewShape(); TDataStd_Name.Set_s(root, TCollection_ExtendedString('TPM-2 hardware'))
    label = {}; fn_of = {}
    for k, s in sorted(shapes.items(), key=lambda x: (x[1]['bom'], x[1]['body'], -x[1]['n'])):
        if k in bad:
            continue
        nm = re.sub(r'[^A-Za-z0-9._-]', '_', s['bom']); used[nm] += 1
        fn = nm + (f'_{used[nm]}' if used[nm] > 1 else '')
        w = STEPControl_Writer(); w.Transfer(s['solid'], STEPControl_AsIs); w.Write(os.path.join(out, 'parts', fn + '.step'))
        fn_of[k] = fn + '.step'; label[k] = tool.AddShape(s['solid'], False); TDataStd_Name.Set_s(label[k], TCollection_ExtendedString(fn))
        rows.append(dict(file=fn + '.step', bom=s['bom'], n=s['n'], length=s['L'], diameter=s['D'], surfaces=s['surf'], volume=round(s['vol'], 3), over_mesh=round(s['vol'] / s['mesh'], 4), off_mm=round(s['off'], 5), first=s['first']))
    n = 0; places = []
    for name, k, R, o, group, col in placed:
        if k in bad:
            continue
        c = tool.AddComponent(root, label[k], TopLoc_Location(trsf(R, o))); TDataStd_Name.Set_s(c, TCollection_ExtendedString(name)); n += 1
        places.append([name, fn_of[k], group, col, [round(float(x), 9) for x in np.asarray(R).T.ravel()], [round(float(x), 6) for x in o]])
    tool.UpdateAssemblies()
    w = STEPCAFControl_Writer(); w.SetNameMode(True); w.Transfer(doc, STEPControl_AsIs); w.Write(os.path.join(out, 'hardware.step'))
    rep = dict(shapes=len(rows), bodies=n, parts=rows, places=places, left={k: dict(n=len(v), why=v[0][1], first=v[0][0], names=sorted({q[0] for q in v})) for k, v in sorted(left.items())})
    # the file read back: as many solids, as much steel
    from OCP.STEPControl import STEPControl_Reader
    rd = STEPControl_Reader(); rd.ReadFile(os.path.join(out, 'hardware.step')); rd.TransferRoots(); sh = rd.OneShape()
    e = TopExp_Explorer(sh, TopAbs_SOLID); nb = 0
    while e.More():
        nb += 1; e.Next()
    want = sum(s['vol'] * s['n'] for k, s in shapes.items() if k not in bad)
    assert nb == n and abs(volume(sh) / want - 1) < 1e-6, (nb, n, volume(sh), want)
    rep['read_back'] = dict(solids=nb, volume=round(volume(sh), 3))
    json.dump(rep, open(os.path.join(out, 'step.json'), 'w'), indent=None, separators=(',', ':'), ensure_ascii=False)
    print(f"step: {len(rows)} shapes, {n} bodies in place; left {sum(len(v) for v in left.values())} parts of {len(left)} kinds")
    turned_left = {k: v[0] for k, v in left.items() if not (k.startswith(FLAT) or 'spring' in k or 'gear' in k)}
    for k, v in turned_left.items():
        print('  left:', k, *v, len(left[k]))


if __name__ == '__main__':
    main()
