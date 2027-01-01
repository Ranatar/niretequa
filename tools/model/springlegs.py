"""rev. 0.19: the legs of the torsion springs and the holes they sit in. Until then a torsion spring was a coil on its pin
and nothing more: the notes named its legs, the parts had no holes for them, and nobody could see what the coil turns
against what.

    python3 tools/model/springlegs.py          -> data/spring_legs.json: every spring's two legs, found, not drawn: from an
                                                  end of the coil straight along the axis into the neighbour, or along the
                                                  tangent (then, if needed, bent along the axis) into the part it holds; the
                                                  shortest that stands 0.15 mm clear of everything else
    apply(out)  (parts.build)                     the legs on the coils and the holes (0.2 mm wider than the wire) in the
                                                  parts, in any state of the machine: a leg turns with its part
"""
import os, json, math
import numpy as np
import geo
from geo import cyl

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DATA = os.path.join(ROOT, 'data', 'spring_legs.json')
EMBED, CLEAR, HOLE = 1.6, 0.15, 0.2
# spring: (wire, the parts that may take leg a, the parts that may take leg b)
SPRINGS = {
    'hammer spring': (0.8, ['hammer collar'], ['hammer cocking lever']),
    'hammer sear spring': (0.3, ['hammer sear'], ['U-frame arm and hammer post']),
    'memory pawl spring B': (0.4, ['memory pawl B'], ['sector bracket', 'motor cheek 175']),
    'memory pawl spring C': (0.4, ['memory pawl C'], ['sector bracket', 'motor cheek 175']),
    'sector return spring B': (0.5, ['memory sleeve B', 'memory sector B'], ['sector bracket', 'motor cheek 175']),
    'sector return spring C': (0.5, ['memory sleeve C', 'memory sector C'], ['sector bracket', 'motor cheek 175']),
    'memory pawl spring H': (0.4, ['H pawl'], ['H bracket']),
    'sector return spring H': (0.4, ['H sleeve'], ['H bracket']),
    'line space pawl spring': (0.25, ['line space pawl'], ['line space pinion', 'return lever']),
    'back pawl spring': (0.3, ['back pawl'], ['back lever B']),
    'carriage release key spring': (0.3, ['carriage release key'], ['carriage release bracket']),
    'cycle stop latch spring': (0.35, ['cycle stop latch'], ['cycle stop latch post']),
    'tier spring': (0.8, ['tier crank'], ['key return bar post -1']),                       # rev. 0.27
    'winding click spring': (0.6, ['winding click'], ['rear cheek right']),
    'W latch spring': (0.3, ['W latch pawl'], ['W wire bracket']),
    'margin lock spring': (0.3, ['margin lock bellcrank'], ['escapement bracket']),
    'bell spring': (0.3, ['bell lever'], ['bell bracket']),
    'bell finger spring': (0.2, ['bell finger tab'], ['bell lever']),
}


def tube(m):
    """a coil's tube: its axis' number, centre, length, outer radius"""
    b = np.array(m.bounding_box()); d = b[3:] - b[:3]
    ax = int(np.argmin([abs(d[(k + 1) % 3] - d[(k + 2) % 3]) for k in range(3)]))
    return ax, (b[:3] + b[3:]) / 2, float(d[ax]), float(d[(ax + 1) % 3] / 2)


def com(m):
    """the centre of a mesh's volume (whatever the order of its triangles)"""
    M = m.to_mesh(); V = np.asarray(M.vert_properties)[:, :3].astype(float); T = np.asarray(M.tri_verts)
    o = V.mean(0); a, b, c = (V[T[:, k]] - o for k in range(3))
    v = np.einsum('ij,ij->i', a, np.cross(b, c)) / 6
    return o + (v[:, None] * (a + b + c) / 4).sum(0) / v.sum()


def wire(pts, r):
    """a bent wire through the points"""
    return geo.union([cyl(tuple(p), tuple(q), r, 10) for p, q in zip(pts[:-1], pts[1:])] +
                     [geo.Manifold.sphere(r, 10).translate(tuple(p)) for p in pts[1:-1]])


def _angle(c0, c1, ax, m):
    q = com(m) - c1; u, v = (ax + 1) % 3, (ax + 2) % 3
    return math.atan2(q[v], q[u]), math.hypot(q[u], q[v])


def load():
    return json.load(open(DATA)) if os.path.exists(DATA) else {}


_L = {}


def legs_of(by, only=None):
    """for a built machine: {spring: (the coil's mesh, [(part, wire's mesh, hole's mesh)])}"""
    if 'd' not in _L:
        _L['d'] = load()
    out = {}
    for n, e in _L['d'].items():
        if n not in by or (only and n != only):
            continue
        sp = by[n]; ax, c, L, R = tube(sp.mesh); c0 = np.array(e['c']); got = []
        for g in e['legs']:
            if g['to'] not in by:
                continue
            a, rad = _angle(c0, c, ax, by[g['to']].mesh)
            da = (a - g['ang'] + math.pi) % (2 * math.pi) - math.pi if g['rad'] > 0.3 else 0.0
            if abs(da) < 1e-4:
                da = 0.0
            u, v = (ax + 1) % 3, (ax + 2) % 3
            pts = []
            for p in g['pts']:
                q = np.array(p) - c0; w = q.copy()
                w[u] = q[u] * math.cos(da) - q[v] * math.sin(da); w[v] = q[u] * math.sin(da) + q[v] * math.cos(da)
                pts.append(w + c)
            hole = wire(pts, e['d'] / 2 + HOLE / 2)
            got.append((g['to'], wire(pts, e['d'] / 2), hole))
        out[n] = (sp.mesh, got)
    return out


# the physics compares the parts' shapes from state to state to find their poses; a hole that turns with its part to within
# a few hundredths of a degree would make it a part that bends: physics/snapshot.py takes the machine without the legs
OFF = [False]


def apply(out):
    import parts as PT
    if OFF[0]:
        return out
    by = {p.name: p for p in out}
    rep = {}
    for n, (coil, got) in legs_of(by).items():
        s = PT.copy_part(by[n]); s.coil = coil; s.legs = [w for _, w, _ in got]
        for to, w, h in got:
            s.mesh = s.mesh + w
            t = rep.get(to) or PT.copy_part(by[to]); t.mesh = t.mesh - h; rep[to] = t
        rep[n] = s
    return [rep.get(p.name, p) for p in out]


def plan():
    """find the legs"""
    import sys
    import trimesh
    import parts as PT
    _L['d'] = {}
    import springlegs as me; me._L['d'] = {}
    ps = PT.build(PT.State()); by = {p.name: p for p in ps}
    import scenarios as SC
    # the sectors' springs: their fixed legs keep clear of the sectors in every position
    SW = [x for st in [PT.State(frames={'B': f, 'C': f_, 'H': f}) for f, f_ in ((2.0, 6.0), (4.0, 4.0), (6.0, 2.0), (8.0, 8.0), (8.0, 0.0), (0.0, 8.0))] +
          [SC.cycle_state(a, 3, 2) for a in (75.0, 110.0, 142.0, 205.0)] for x in PT.build(st)
          if x.name.startswith(('memory sector', 'memory sleeve', 'memory pawl', 'H sleeve', 'H pawl')) and 'spring' not in x.name] if any(k in n for n in SPRINGS for k in ('sector',)) else []
    # the back pawl's and the line space pawl's springs ride on turning parts: their legs are tried in the states themselves
    MOVING = {'back pawl spring': [q for q, t in SC.escape_states() if ('back mem=0' in t or 'back mem=17' in t or 'bksp' in t) and 'car 60u' in t],
              'line space pawl spring': [PT.State(slide_u=(PT.P.MARK_REF_U + 4) * f, frames={'O': 16.0 * f}, mem={'H': float(k), 'B': 4.0}) for k in (2, 4, 6, 10) for f in (0.3, 1.0)] +
              [PT.State(ret_lever=f, line_space=l) for l in (1.0, 2.0) for f in (0.1, 0.3, 0.6, 1.0)]}

    def ridden(n, d, c, ax, leg):
        """the first part the leg meets in the states of MOVING, or None"""
        for bl in BUILT[n]:
            _L['d'] = {n: dict(d=d, c=c, legs=[leg])}
            for to, w, h in legs_of(bl)[n][1]:
                bb = w.bounding_box()
                for q_ in bl.values():
                    q = q_.mesh.bounding_box()
                    if q_.name == n or any(bb[k] > q[k + 3] or q[k] > bb[k + 3] for k in range(3)):
                        continue
                    m = q_.mesh - h if q_.name == to else q_.mesh
                    if (w ^ m).volume() > 1e-3:
                        return q_.name
        return None
    BUILT = {n: [{x.name: x for x in PT.build(st)} for st in sts] for n, sts in MOVING.items() if len(sys.argv) < 2 or any(a_ in n for a_ in sys.argv[1:])}
    from trimesh.ray.ray_triangle import RayMeshIntersector
    res = {}
    for n, (d, la, lb) in SPRINGS.items():
        if len(sys.argv) > 1 and not any(a_ in n for a_ in sys.argv[1:]):
            res[n] = load()[n]; continue
        ax, c, L, R = tube(by[n].mesh); u, v = (ax + 1) % 3, (ax + 2) % 3; rr = R - d / 2
        E = np.eye(3); REACH = 36.0
        near = [p for p in ps if p.name != n and all(np.array(p.mesh.bounding_box())[k] < c[k] + REACH and np.array(p.mesh.bounding_box())[k + 3] > c[k] - REACH for k in range(3))]
        Vs, Fs, own, k0 = [], [], [], 0
        for i, p in enumerate(near):
            M = p.mesh.to_mesh(); V = np.asarray(M.vert_properties)[:, :3]; T = np.asarray(M.tri_verts)
            t3 = V[T]; keep = ((t3.max(1) > c - REACH) & (t3.min(1) < c + REACH)).all(1); T = T[keep]
            Vs.append(V); Fs.append(T + k0); own += [i] * len(T); k0 += len(V)
        tm = trimesh.Trimesh(np.vstack(Vs), np.vstack(Fs), process=False); own = np.array(own); RI = RayMeshIntersector(tm)

        def first(o, dr):
            """per ray: [(distance, part)] sorted"""
            loc, ir, it = RI.intersects_location(o, dr, multiple_hits=True)
            H = [[] for _ in o]
            for l, i, t in zip(loc, ir, it):
                H[i].append((float((l - o[i]) @ dr[i]), near[own[t]].name))
            return [sorted(h) for h in H]
        used, legs = [], []
        laid = [wire([np.array(p) for p in g['pts']], e['d'] / 2 + CLEAR) for m_, e in res.items() for g in e['legs']]
        inner = cyl(tuple(c - E[ax] * L * 0.4), tuple(c + E[ax] * L * 0.4), max(0.3, R - d - 0.3), 16)
        core = {p.name for p in near if (inner ^ p.mesh).volume() > 0.05}       # what the coil is wound round: it touches it
        for part_list in (la, lb):
            tg = [x for x in part_list if x in by]; cand = []
            starts = []
            side0 = float(np.sign(round(legs[0]['pts'][0][ax] - c[ax], 2))) if legs else 0.0      # the legs leave the coil at its two ends
            for s, off in ((-1, 0.0), (1, 0.0), (-1, 0.2), (1, 0.2), (-1, 0.5), (1, 0.5)):
                if s == side0:
                    continue
                for th in range(0, 360, 10):
                    w = np.radians(th); p = c.copy() + E[u] * rr * math.cos(w) + E[v] * rr * math.sin(w) + E[ax] * s * max(0.0, L / 2 - d / 2 - off)
                    starts.append((p, s, w))
            def seek(o, dr, base, mk):
                o, dr = np.array(o), np.array(dr)
                for i, h in enumerate(first(o + dr * 1e-3, dr)):
                    for j, (t, nm) in enumerate(h):
                        if t < 0.02:
                            continue
                        if nm in tg:
                            nx = [q for q, m_ in h[j + 1:] if m_ == nm]
                            cand.append((base[i] + t, mk(i, t + min(EMBED, (nx[0] - t) if nx else 9)), nm, (nx[0] - t) if nx else 9.0))
                        break
            seek([p for p, _, _ in starts], [E[ax] * s for _, s, _ in starts], [0.0] * len(starts), lambda i, t: [starts[i][0], starts[i][0] + E[ax] * starts[i][1] * t])
            tang = [(p, s, hd * (-math.sin(w) * E[u] + math.cos(w) * E[v])) for p, s, w in starts for hd in (1, -1)]
            seek([p for p, _, _ in tang], [q for _, _, q in tang], [1.0] * len(tang), lambda i, t: [tang[i][0], tang[i][0] + tang[i][2] * t])
            free = [min([t for t, _ in h if t > 0.02] or [99.0]) for h in first(np.array([p for p, _, _ in tang]) + 1e-3 * np.array([q for _, _, q in tang]), np.array([q for _, _, q in tang]))]
            B = [(p + q * l, q, l, p, s2) for (p, s, q), f in zip(tang, free) for l in np.arange(1.0, min(20.0, f - 0.3), 1.0) for s2 in (1, -1)]
            if B:
                seek([b[0] for b in B], [E[ax] * b[4] for b in B], [2.0 + b[2] for b in B], lambda i, t: [B[i][3], B[i][0], B[i][0] + E[ax] * B[i][4] * t])
            cand.sort(key=lambda x: x[0] + (0 if x[3] >= 1.0 else 6.0))
            ok = None; why = {}
            for cost, pts, nm, th_ in cand[:12000]:
                if th_ < 0.45:
                    why['skin'] = why.get('skin', 0) + 1
                    continue
                w = wire(pts, d / 2 + CLEAR); w0 = wire(pts, d / 2 - 0.02); bb = w.bounding_box()
                if used and (w ^ used[0]).volume() > 1e-4:
                    why['leg a'] = why.get('leg a', 0) + 1
                    continue
                bad = False
                for p in near:
                    if p.name == nm:
                        continue
                    q = p.mesh.bounding_box()
                    if any(bb[k] > q[k + 3] or q[k] > bb[k + 3] for k in range(3)):
                        continue
                    if ((w0 if p.name in core else w) ^ p.mesh).volume() > 1e-4:
                        bad = p.name; break
                if bad:
                    why[bad] = why.get(bad, 0) + 1
                    continue
                if any((w ^ x).volume() > 1e-4 for x in laid):
                    why['laid'] = why.get('laid', 0) + 1
                    continue
                if part_list is lb and ('memory' in n or 'sector' in n):
                    for q_ in SW:
                        q = q_.mesh.bounding_box()
                        if any(bb[k] > q[k + 3] or q[k] > bb[k + 3] for k in range(3)):
                            continue
                        if ((w0 if q_.name in core else w) ^ q_.mesh).volume() > 1e-4:
                            bad = q_.name; break
                    if bad:
                        why['swept ' + bad] = why.get('swept ' + bad, 0) + 1
                        continue
                # the hole's walls: the target round the embedded end is there
                h = cyl(tuple(pts[-1]), tuple(pts[-1] - (pts[-1] - pts[-2]) / np.linalg.norm(pts[-1] - pts[-2]) * min(1.0, th_)), d / 2 + 0.45, 12)
                if (h ^ by[nm].mesh).volume() / h.volume() < 0.8:
                    why['thin'] = why.get('thin', 0) + 1
                    continue
                if n in BUILT:
                    a_, rad_ = _angle(c, c, ax, by[nm].mesh)
                    hit = ridden(n, d, [float(x) for x in c], ax, dict(to=nm, pts=[[float(x) for x in p] for p in pts], ang=a_, rad=rad_))
                    if hit:
                        why['rides into ' + hit] = why.get('rides into ' + hit, 0) + 1
                        continue
                ok = (cost, pts, nm, th_); break
            if ok is None:
                print(f'{n}: NO leg to {tg}; candidates {len(cand)}', sorted(why.items(), key=lambda x: -x[1])[:6]); continue
            a, rad = _angle(c, c, ax, by[ok[2]].mesh)
            legs.append(dict(to=ok[2], pts=[[round(float(x), 3) for x in p] for p in ok[1]], ang=round(a, 6), rad=round(rad, 3)))
            used = [wire(ok[1], d / 2 + 0.3)]
            print(f'{n}: {ok[2]}, {len(ok[1]) - 1} pieces, {ok[0]:.1f} mm, embed {min(EMBED, ok[3]):.2f}, rad {rad:.1f}', flush=True)
        res[n] = dict(d=d, c=[round(float(x), 4) for x in c], legs=legs)
    res.update({n: e for n, e in load().items() if e.get('hand')})        # rev. 0.21: laid by hand (balancelegs.py)
    return res


if __name__ == '__main__':
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: F401
    r = plan(); json.dump(r, open(DATA, 'w'), indent=1); print(DATA, sum(len(e['legs']) for e in r.values()), 'legs')
