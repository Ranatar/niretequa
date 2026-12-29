"""rev. 0.24: the hooks of the extension springs and what they are hooked on. Until then an extension spring was a coil whose flat
ends touched its two parts: it could not pull. Now each of its ends is a loop of its own wire, a U in a plane through the spring's
axis: round a pin (the pin's axis stands across the loop), through the eye of a lug (the eye's axis lies in the loop's plane) or
tied to a cord.

    part = hooked(name, group, p0, p1, D, d, ends, bom, note, mov, ...)   p0, p1: where the loops' wire turns (its middle);
                                                                          ends: two of pin(r, v), eye(t, v), cord(v)
    eye_lug(hole, root, axis, ...)                                        the lug of an eye for a printed part
    apply(out)                                                            (parts.build) the coil between its loops, and the wires

A spring is built in any state from its two points: the loops keep their size, the coil between them stretches."""
import math
import numpy as np
import geo
from geo import cyl

GAP = 0.05                      # the wire off what it goes round
G_STEEL = 79300.0               # N/mm2


def pin(r, v, d, D, more=0.0):
    """a loop round a pin of radius r; v: the direction across the spring in the loop's plane; -> (v, the loop's half width, from
    the wire's turn to the coil); more: farther to the coil, where the pin's shoulders are wide"""
    w = max(r + d / 2 + GAP, (D - d) / 2)
    return tuple(v), w, 2 * r + d + 2 * GAP + 0.3 + more + (0.6 if w > (D - d) / 2 + 0.1 else 0.0)


def eye(t, v, d, D, edge=1.4):
    """a loop through the eye of a lug t thick, v along the eye's axis"""
    w = (D - d) / 2
    return tuple(v), w, max(w + 0.4, edge + sag(t, w) / 2 + d / 2 + 0.25)


def cord(v, d, D):
    w = (D - d) / 2
    return tuple(v), w, w + 0.6


def sag(t, w):
    """how far the loop's arc of radius w goes back within half the lug's thickness"""
    return w - math.sqrt(max(0.0, w * w - t * t / 4))


def eye_r(t, d, D):
    return d / 2 + sag(t, (D - d) / 2) / 2 + 0.12


def eye_lug(hole, root, axis, t, d, D, r=1.4):
    """a flat lug t thick (axis: across it, the eye's axis) from root to the eye at hole, rounded; and the eye's cutter"""
    a = np.asarray(axis, float); a /= np.linalg.norm(a); h, q = np.asarray(hole, float), np.asarray(root, float)
    c = lambda p, rr, tt: cyl(tuple(p - a * tt / 2), tuple(p + a * tt / 2), rr, 24)
    return geo.Manifold.batch_hull([c(h, r, t), c(q, r, t)]) - c(h, eye_r(t, d, D), t + 2.0)


def turn_at(hole, u, t, d, D):
    """where the wire turns in an eye whose axis goes through hole; u: from the eye along the spring to its other end"""
    return np.asarray(hole, float) - np.asarray(u, float) / np.linalg.norm(u) * sag(t, (D - d) / 2) / 2


def round_pin(axis_pt, u, r, d):
    return np.asarray(axis_pt, float) - np.asarray(u, float) / np.linalg.norm(u) * (r + d / 2 + GAP)


def loops(h):
    """the two wires' middle lines, each from the coil's end on: [[points], [points]]"""
    p0, p1 = np.array(h['p0'], float), np.array(h['p1'], float); u = (p1 - p0) / np.linalg.norm(p1 - p0); rm = (h['D'] - h['d']) / 2; out = []
    for p, s, (v, w, L) in ((p0, 1.0, h['ends'][0]), (p1, -1.0, h['ends'][1])):
        n = s * u; v = np.array(v, float); v = v - (v @ u) * u; v /= np.linalg.norm(v)
        P = [p + n * (L + h['d'] / 2) + v * rm]
        if L - w > 0.05:
            P.append(p + n * w + v * w)
        P += [p + n * (w - w * math.cos(a)) + v * w * math.sin(a) for a in np.radians(np.arange(75, -91, -15))]
        if L - w > 0.45:                                     # the wire's end stands short of the coil
            P.append(p + n * (L - 0.25) - v * w)
        out.append([q for i, q in enumerate(P) if i == 0 or np.linalg.norm(q - P[i - 1]) > 0.02])
    return out


def coil_ends(h):
    p0, p1 = np.array(h['p0'], float), np.array(h['p1'], float); u = (p1 - p0) / np.linalg.norm(p1 - p0)
    return p0 + u * h['ends'][0][2], p1 - u * h['ends'][1][2]


def turns(h):
    """the close-wound turns of the coil at rest"""
    a, b = coil_ends(h); return int(np.linalg.norm(b - a) / (1.04 * h['d']))


def rate(h):
    """N/mm of the coil as it is wound at rest"""
    return G_STEEL * h['d'] ** 4 / (8 * (h['D'] - h['d']) ** 3 * max(1, turns(h)))


def hooked(name, group, p0, p1, D, d, ends, bom, note, mov, a=None, b=None, st=None, mat='сталь'):
    import parts as PT
    p0, p1 = [float(x) for x in p0], [float(x) for x in p1]
    h = dict(p0=p0, p1=p1, D=float(D), d=float(d), ends=[(tuple(float(x) for x in v), float(w), float(L)) for v, w, L in ends])
    assert np.linalg.norm(np.array(p1) - p0) > h['ends'][0][2] + h['ends'][1][2] + 3 * d, f'{name}: no room for the coil'
    q = PT.spring(name, group, *coil_ends(h), D / 2, bom, note, mov, wire=d, mat=mat)
    if a and b and (st is None or st == PT.State()):
        PT.SPRING_ENDS[name] = (a, b, p0, p1)
    q.hook = h
    return q


def apply(out):
    """the loops on the coils (without them for the physics' poses: springlegs.OFF)"""
    import parts as PT
    import springlegs as SL
    if SL.OFF[0]:
        return out
    res = []
    for p in out:
        h = getattr(p, 'hook', None)
        if h:
            q = PT.copy_part(p); L = loops(h); q.coil = p.mesh; q.legs = [SL.wire(w, h['d'] / 2) for w in L]; q.legpts = [[list(map(float, x)) for x in w] for w in L]
            for w in q.legs:
                q.mesh = q.mesh + w
            p = q
        res.append(p)
    return res


def specs(parts):
    """{spring: dict(d, legs=[dict(pts)])} as in data/spring_legs.json, for the wound wire of STEP"""
    return {p.name: dict(d=p.hook['d'], legs=[dict(pts=w) for w in p.legpts]) for p in parts if getattr(p, 'hook', None) and getattr(p, 'legpts', None)}
