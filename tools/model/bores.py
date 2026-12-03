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


def _decide(a, b, v):
    """-> (host, guest, scope) or (None, None, reason)."""
    if 'ref' in (a.kind, b.kind):                 # the sheet on the roller: only in the pictures, the sheet gives way
        return (a, b, 'view') if a.kind == 'ref' else (b, a, 'view')
    if {a.name, b.name} == {'rotate amplifier', 'tape slider MGN7H'}:   # the output pin in the M2 hole of the carriage's top
        return (b, a, 'view') if a.name == 'rotate amplifier' else (a, b, 'view')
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
    return cut, left


def apply(parts, cuts, scope):
    """{host name: new mesh} for scope 'stl' (no inlays) or 'view' (all); hosts that would fall apart keep their mesh
    (listed in the second result)."""
    by = {p.name: p for p in parts}
    guests = {}
    for c in cuts:
        if scope == 'stl' and c['scope'] == 'view':
            continue
        if c['host'] in by and c['guest'] in by:
            h, g = c['host'], c['guest']
            # the other way round when the cut would split the host (a post that goes into a spool, a pinion on a crank)
            m2 = by[h].mesh - by[g].mesh
            if (m2.is_empty() or len(m2.decompose()) > len(by[h].mesh.decompose())) and c['scope'] != 'view':
                h, g = g, h
            guests.setdefault(h, []).append(g)
    out, split = {}, []
    for h, gs in guests.items():
        m0 = by[h].mesh
        n0 = len(m0.decompose())
        m = m0
        for g in gs:
            m2 = m - by[g].mesh
            if m2.is_empty() or len(m2.decompose()) > n0:
                split.append((h, g))
                continue
            m = m2
        if m is not m0:
            out[h] = m
    return out, split
