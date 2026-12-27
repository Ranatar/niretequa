"""rev. 0.21a: the names of the bought rods, pins, axles and strips by their real sizes. A name such as rod3x30 was given when the
part was first drawn; the part was then lengthened or cut in the model and the name stayed (46 of them were wrong, by up to
38 mm, and the list of purchases with them). Now the size in a name is measured on the part at rest:

    python3 tools/model/stock.py        -> data/stock.json {part: name}
    apply(out)   (parts.build)          the names on the parts, in any state
    check(parts) (build.py)             stops the build if a part's size and its name differ

A name is KINDxL: rod3x45_5 -- 3 mm, 45.5 mm long; _head -- a head or a collar on it, _finger -- a finger, a hook or a roller
fixed across it (L is the rod's own way along its axis)."""
import os, sys, json, re
import numpy as np

DATA = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), 'data', 'stock.json')
ROUND = re.compile(r'^(cfrod|rod|pin|shaft|rivet)(\d+(?:_\d+)?)x(\d+(?:_\d+)?(?:\+\d+(?:_\d+)?)*)(_M4|_head|_finger)?$')
STRIP = re.compile(r'^strip4x3x\d+(_\d+)?$')
num = lambda x: ('%.1f' % x).rstrip('0').rstrip('.').replace('.', '_')


def sizes(m):
    """the sizes of a body along the frame that wraps it closest, small to large, and the widest circle across the longest"""
    M = m.to_mesh(); V = np.asarray(M.vert_properties)[:, :3].astype(float)
    best = None
    c = V - V.mean(0); w, E = np.linalg.eigh(c.T @ c)
    for F in (np.eye(3), E.T):
        L = c @ F.T; s = np.ptp(L, axis=0)
        if best is None or np.prod(s) < np.prod(best[0]) - 1e-3:
            best = (s, L)
    s, L = best; k = int(np.argmax(s)); q = np.delete(L, k, 1); q = q - (q.max(0) + q.min(0)) / 2
    return np.sort(s), 2 * float(np.hypot(*q.T).max())


def name(p):
    """the part's true name, or None where the name carries no size to check"""
    b = p.bom or ''
    if p.kind not in ('buy', 'cut'):
        return None
    if STRIP.match(b):
        return 'strip4x3x' + num(sizes(p.mesh)[0][2])
    g = ROUND.match(b)
    if not g:
        return None
    ms = p.mesh.decompose(); s, D = sizes(ms[0]); d = float(g[2].replace('_', '.'))
    Ls = '+'.join(dict.fromkeys(num(x) for x in sorted((sizes(x)[0][2] for x in ms), reverse=True)))      # a pair of two lengths: rod3x45_5+29
    round_ = s[1] - s[0] < 0.12 * D and D < 3 * d
    if round_ and abs(D - d) <= 0.45:                    # plain: its own diameter (the model's circles are inscribed polygons)
        return f"{g[1]}{g[2] if abs(D - d) < 0.2 else num(D)}x{Ls}{g[4] or ''}"
    return f"{g[1]}{g[2]}x{Ls}" + (g[4] or ('_head' if round_ else '_finger'))


_T = {}


def table():
    if 't' not in _T:
        _T['t'] = json.load(open(DATA, encoding='utf-8')) if os.path.exists(DATA) else {}
    return _T['t']


def apply(out):
    t = table()
    if not t:
        return out
    import parts as PT
    res = []
    for p in out:
        b = t.get(p.name)
        if b and b != p.bom:
            p = PT.copy_part(p); p.bom = b
        res.append(p)
    return res


def check(parts):
    bad = [(p.name, p.bom, n) for p in parts for n in [name(p)] if n and n != p.bom]
    assert not bad, f'names and sizes differ (python3 tools/model/stock.py): {bad[:6]}'


def main():
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: F401
    import parts as PT
    import stock as me                                   # the module parts.py takes the names from
    old = me.table(); me._T['t'] = {}
    ps = PT.build(PT.State()); new = {}
    for p in ps:
        n = name(p)
        if n and n != p.bom:
            new[p.name] = n
            print(f'{p.name}: {p.bom} -> {n}')
    json.dump(dict(sorted(new.items())), open(DATA, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    print(len(new), 'names;', len(set(new) ^ set(old)), 'parts changed')


if __name__ == '__main__':
    main()
