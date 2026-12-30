"""rev. 0.15: parts that sit in other parts -- pins, axles and shafts in bosses and hubs, screws in their holes, a part
set into a pocket of another -- were modelled overlapping: the host had no hole. The checks allow these overlaps
(checks.ALLOW), but the printed part then has no hole for its pin, and the page and the pictures show the two
surfaces flickering through each other where they lie in one plane.

plan(parts)  finds every overlap at rest and decides which part takes the hole (the host) and which sits in it
             (the guest), or why the pair is left alone (gear teeth in mesh, parts moving against each other that are
             not round axles, the paper on the roller);
apply(...)   cuts the guests out of the hosts: for the printed files ('stl': not the silver inlays, which are printed
             with their panel) or for the pictures and the page ('view': the inlays too).
A cut that would split a host into more pieces is not made (it is listed)."""
import re
import checks

AXLE = re.compile(r'(axle|shaft|\bpin\b|pin [a-z0-9]|\brod\b|rod [A-Z]|axis|arbor|screw|grub|bushing|clip|spindle)')
GEARS = {frozenset(p) for p in (('governor gear', 'governor pinion'), ('carriage rack', 'escapement wheel and pinion'),
                                  ('barrel gear', 'int1 pinion'), ('int1 gear', 'int2 pinion'), ('winding gear', 'winding pinion'))}
RAILS = re.compile(r'\brail\b')
# rev. 0.16c: the fasteners of fasteners.py and feet.py: they always sit in the other part (a screw's head in a rail's
# counterbore, an insert in a part whose name looks like an axle's, a screw in a case inlay)
FAST = re.compile(r'^(screw|grub|insert|nut|T-nut|washer|bracket) ')


def _decide(a, b, v):
    """-> (host, guest, scope) or (None, None, reason)."""
    if 'ref' in (a.kind, b.kind):                 # the sheet on the roller: only in the pictures, the sheet gives way
        return (a, b, 'view') if a.kind == 'ref' else (b, a, 'view')
    ca, cb = a.name.startswith('wire cord in '), b.name.startswith('wire cord in ')
    if ca != cb:                 # rev. 0.25: a cord goes through whatever its housing ends on, never the other way (it moves with that end)
        return (b, a, 'all') if ca else (a, b, 'all')
    if {a.name, b.name} == {'rotate amplifier', 'tape clamp'}:   # the output pin in the plate on the carriage (rev. 0.16d)
        return (b, a, 'view') if a.name == 'rotate amplifier' else (a, b, 'view')
    fa, fb = bool(FAST.match(a.name)), bool(FAST.match(b.name))
    if fa != fb:
        return (b, a, 'all') if fa else (a, b, 'all')
    if frozenset((a.name, b.name)) in GEARS:
        return None, None, 'зубья в зацеплении'
    if a.kind == 'inlay' or b.kind == 'inlay':
        if a.kind == 'inlay' and b.kind == 'inlay':
            h, g = (a, b) if a.mesh.volume() >= b.mesh.volume() else (b, a)
        else:
            h, g = (b, a) if a.kind == 'inlay' else (a, b)
        return h, g, 'view'
    if RAILS.search(a.name) or RAILS.search(b.name):            # a carriage on its rail: the rail goes through it
        return (b, a, 'all') if RAILS.search(a.name) else (a, b, 'all')
    ax_a, ax_b = bool(AXLE.search(a.name)), bool(AXLE.search(b.name))
    if ax_a != ax_b:
        h, g = (b, a) if ax_a else (a, b)
    elif (a.kind == 'buy') != (b.kind == 'buy'):
        h, g = (b, a) if a.kind == 'buy' else (a, b)
    else:
        h, g = (a, b) if a.mesh.volume() >= b.mesh.volume() else (b, a)
    if h.mov != g.mov and not AXLE.search(g.name):
        return None, None, f'движутся друг против друга ({h.mov} / {g.mov})'
    return h, g, 'all'


def plan(parts):
    """[dict(host, guest, scope, vol)] and [dict(a, b, vol, why)] for every overlap at rest."""
    by = {p.name: p for p in parts}
    cut, left = [], []
    for a, b, v in checks.interferences(parts, skip_allowed=False):
        h, g, s = _decide(by[a], by[b], v)
        if h is None:
            left.append(dict(a=a, b=b, vol=round(v, 2), why=s))
        else:
            cut.append(dict(host=h.name, guest=g.name, scope=s, vol=round(v, 2)))
    return cut + _reamed(parts), left


# rev. 0.18g: a hole is drawn as a polygon inside its circle: its sides stand r(1 - cos(pi/n)) nearer the axis, and the
# 0.05 mm of play of a 3 mm axle (12 sides) were gone -- a real round rod did not go in. The holes in which a round rod
# turns or slides, and those of the cams and hubs set-screwed on their shafts, are reamed to the rod's true circle
# (the polygon round it), with REAM_GAP of play where the parts move against each other. Press fits stay as drawn
REAM_GAP = 0.05
REAM_SIDES = 48


def _round_rod(m):
    """(centre, axis, r, half length down, up) of a mesh that is one round cylinder of 12 sides and more, or None"""
    import numpy as np, geo
    V = np.asarray(geo.to_arrays(m)[0], float)
    if len(V) < 24 or len(V) > 200 or len(V) % 2:
        return None
    c = V.mean(0)
    _, E = np.linalg.eigh((V - c).T @ (V - c))
    for k in (2, 0):
        a = E[:, k]; t = (V - c) @ a
        r = np.linalg.norm((V - c) - np.outer(t, a), axis=1)
        if np.ptp(r) < 2e-3 and np.ptp(t) > 1.0 and np.sum(t > t.max() - 1e-3) == len(V) // 2:
            return c, a, float(r.mean()), float(t.min()), float(t.max())
    return None


def _ream(q, gap):
    """the reamer: a polygon round the circle of the rod q, gap wider"""
    import math, geo
    c, a, r, t0, t1 = _round_rod(q.mesh)
    return geo.cyl(tuple(c + t0 * a), tuple(c + t1 * a), (r + gap) / math.cos(math.pi / REAM_SIDES), REAM_SIDES)


def _reamed(parts):
    import numpy as np, fasteners as FA
    held = {frozenset((e['a'], e['b'])) for e in FA.load().get('fasteners', []) if e['type'] == 'grub'}
    held |= {frozenset((n, 'cycle shaft')) for n in ('cam detent', 'cam hammer', 'cycle stop arm')}      # screwed to the cam beside, pinned
    bb = checks.bboxes(parts)
    out = []
    for i, g in enumerate(parts):
        if g.kind not in ('buy', 'cut') or FAST.match(g.name) or _round_rod(g.mesh) is None:
            continue
        near = np.all(bb[:, :3] < bb[i, 3:] + 0.1, 1) & np.all(bb[:, 3:] > bb[i, :3] - 0.1, 1)
        for j in np.nonzero(near)[0]:
            h = parts[j]
            fixed = frozenset((g.name, h.name)) in held
            if j == i or h.kind not in ('print', 'cut') or not (fixed or h.mov != g.mov) or h.name.startswith('code comb'):
                continue
            gap = 0.0 if fixed else REAM_GAP
            v = (h.mesh ^ _ream(g, gap)).volume()
            if v > 1e-3 and bodies(h.mesh - _ream(g, gap)) <= bodies(h.mesh):
                out.append(dict(host=h.name, guest=g.name, scope='all', vol=round(v, 3), ream=gap))
    return out


SLIVER = 0.05        # mm3: a shell smaller than this (a cube of 0.37 mm, under the 0.4 mm nozzle) is a sliver of a cut
#                      along a coinciding face, not a body; build.py drops such slivers from the STL


def bodies(m):
    """rev. 0.16c: the solid bodies of a mesh; a cut that leaves a closed cavity (a set screw cut from a hub before the
    shaft's bore, an insert before its screw's hole) adds a shell of negative volume, which is not a piece"""
    return sum(1 for c in m.decompose() if c.volume() > SLIVER)


_GRUB_D = None


def _grub_dir(name):
    """the direction a set screw of fasteners.py points (into its rod), from its entry in data/fasteners.json"""
    global _GRUB_D
    if _GRUB_D is None:
        try:
            import fasteners as _FA
            _GRUB_D = {i + 1: e['d'] for i, e in enumerate(_FA.load().get('fasteners', [])) if e['type'] == 'grub'}
        except Exception:
            _GRUB_D = {}
    try:
        return _GRUB_D.get(int(name.split()[2].split('/')[0]))
    except (IndexError, ValueError):
        return None


def _grub_hole(name, m, host=None, inward=1.5, cap=40.0):   # rev. 0.16d: cap 40 (12 stopped the pulley's screw in the wheel)
    """rev. 0.16c: the hole of a set screw: its own shape is sunk under the hub's face and only touches the shaft, so cut
    by itself it leaves a closed cavity, and where the hub's face is curved (a cam) a cap over it. The hole runs inward
    mm past its inner end (into the shaft's bore) and outward to where it leaves the host's material (rays over its
    section, the farthest first exit and 0.3 mm more; a rim beyond a gap is not reached), at most cap mm"""
    import numpy as np
    from manifold3d import Manifold
    d = _grub_dir(name)
    if d is None:                                   # not one of fasteners.py's: along its axis both ways
        V = np.asarray(m.to_mesh().vert_properties)[:, :3]
        c = V.mean(0)
        w, E = np.linalg.eigh((V - c).T @ (V - c))
        a = E[:, 2]
        return Manifold.batch_hull([m.translate(tuple(-inward * a)), m.translate(tuple(inward * a))])
    d = np.asarray(d, float) / np.linalg.norm(d)
    out = 1.5
    if host is not None:
        import trimesh, geo
        V = np.asarray(m.to_mesh().vert_properties)[:, :3]
        t = V @ (-d)
        end = V[t > t.max() - 1e-3].mean(0)            # the centre of the outer end
        r = float(np.linalg.norm((V - V.mean(0)) - np.outer((V - V.mean(0)) @ d, d), axis=1).max())
        HV, HF = geo.to_arrays(host)
        T = trimesh.Trimesh(HV, HF, process=False)
        u = np.cross(d, [1.0, 0, 0] if abs(d[0]) < 0.9 else [0, 1.0, 0]); u /= np.linalg.norm(u); w_ = np.cross(d, u)
        exits = []
        for k in range(16):
            ang = 2 * np.pi * k / 16
            for rr in (0.0, 0.95 * r):
                o = end + rr * (np.cos(ang) * u + np.sin(ang) * w_) + 0.01 * d
                loc, _, _ = T.ray.intersects_location([o], [-d])
                if len(loc):
                    s_ = np.sort((loc - o) @ (-d))
                    # inside the material at the start: the first hit is where the ray leaves it
                    exits.append(float(s_[0]) if T.contains([o + 0.05 * (-d)])[0] else 0.0)
        if exits:
            out = min(cap, max(exits) + 0.3)
    return Manifold.batch_hull([m.translate(tuple(inward * d)), m.translate(tuple(-max(out, 0.3) * d))])


def apply(parts, cuts, scope):
    """{host name: new mesh} for scope 'stl' (no inlays) or 'view' (all); hosts that would fall apart keep their mesh
    (listed in the second result)."""
    by = {p.name: p for p in parts}
    guests, reams = {}, {}
    for c in cuts:
        if 'ream' in c:                                # rev. 0.18g
            if c['host'] in by and c['guest'] in by:
                reams.setdefault(c['host'], []).append((c['guest'], c['ream']))
            continue
        if scope == 'stl' and c['scope'] == 'view':
            continue
        if c['host'] in by and c['guest'] in by:
            h, g = c['host'], c['guest']
            # the other way round when the cut would split the host (a post that goes into a spool, a pinion on a crank);
            # never for a fastener (rev. 0.16c): a cut that splits its part is listed, not made the other way round
            if not FAST.match(g):
                m2 = by[h].mesh - by[g].mesh
                if (m2.is_empty() or bodies(m2) > bodies(by[h].mesh)) and c['scope'] != 'view':
                    h, g = g, h
            guests.setdefault(h, []).append(g)
    out, split = {}, []
    for h in reams:
        guests.setdefault(h, [])
    for h, gs in guests.items():
        m0 = by[h].mesh
        n0 = bodies(m0)
        m = m0
        for g in gs:
            g0 = by[g].cut if getattr(by[g], 'cut', None) is not None else by[g].mesh      # rev. 0.16d: a screw's head without its drive
            gm = _grub_hole(g, g0, m0) if g.startswith('grub ') and not FAST.match(h) else g0
            m2 = m - gm
            if m2.is_empty() or bodies(m2) > n0:
                split.append((h, g))
                continue
            m = m2
        for g, gap in reams.get(h, ()):
            m2 = m - _ream(by[g], gap)
            if not m2.is_empty() and bodies(m2) <= n0:
                m = m2
        if m is not m0:
            out[h] = m
    return out, split
