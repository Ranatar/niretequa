"""rev. 0.20: what the list of allowed overlaps (checks.ALLOW) hides: the pairs it lets through whose overlap grows when the
machine moves. A press fit, a pin in its bore overlap alike in every state; a part that runs into another does not.
Usage: python3 tools/inspect/hidden.py [MM3]"""
import os, sys, collections
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(ROOT, 'tools', 'model'), os.path.join(ROOT, 'tools')]
import parts as PT, scenarios as SC, params as P, checks

LIM = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
FAST = ('screw', 'insert', 'nut', 'T-nut', 'grub', 'washer', 'bracket')

# a wound band is drawn as one still body between the arbor and the barrel that turn against each other; in the machine its outer
# end goes round with the pins it hangs on (rev. 0.24)
WOUND = {frozenset(('mainspring', f'barrel wall hook pin {i}')) for i in (1, 2)}


def overlaps(st):
    ps = PT.build(st); bb = checks.bboxes(ps); out = {}
    for i, p in enumerate(ps):
        if p.name.startswith(FAST) or p.group == 'case':
            continue
        near = ((bb[:, :3] < bb[i, 3:]).all(1) & (bb[:, 3:] > bb[i, :3]).all(1)).nonzero()[0]
        for j in near:
            q = ps[j]
            if j <= i or q.name.startswith(FAST) or q.group == 'case' or not checks.allowed(p.name, q.name) or frozenset((p.name, q.name)) in WOUND:
                continue
            v = (p.mesh ^ q.mesh).volume()
            if v > 0.05:
                out[(p.name, q.name)] = v
    return out


def states():
    for t in ((0, 0), (10, 7), (5, 3), (3, 5)):
        for a in (30, 75, 110, 142, 160, 175, 205, 250, 300):
            yield f'cycle {a} {t}', SC.cycle_state(float(a), *t)
    for u in (4.0, 17.0, P.SLIDE_MAX_U):
        yield f'slide {u}', PT.State(slide_u=u, frames={'O': 16.0, 'N': 8.0}, mem={'C': max(0.0, u - P.MARK_REF_U)})      # rev. 0.21: the value that lets it go so far
    for f in (0.3, 1.0):
        yield f'return {f}', PT.State(ret_lever=f)
        yield f'release {f}', PT.State(car_release=f)
        yield f'back {f}', PT.State(pressed={46: f}); yield f'back letter {f}', PT.State(pressed={47: f}, esc_mem=4)
        # rev. 0.21: as they come in work: the slides with the sectors at the reading, then back up while the pawls hold
        v = {'B': 8 * f, 'C': 9 * f, 'H': 10 * f}
        yield f'read {f}', PT.State(mem=v, frames=dict(v, W=12 * f))
        yield f'held {f}', PT.State(mem=v)


rest, worst = overlaps(PT.State()), collections.defaultdict(lambda: (0.0, ''))
for lab, st in states():
    for k, v in overlaps(st).items():
        d = v - rest.get(k, 0.0)
        if d > worst[k][0]:
            worst[k] = (d, lab)
RAIL = lambda k: k[0].startswith('rail MGN') and k[1].startswith('MGN')        # the block is drawn without its rail's groove
rows = sorted(((d, k, lab) for k, (d, lab) in worst.items() if d > LIM and not RAIL(k)), reverse=True)
print(f'allowed pairs that overlap more in motion than at rest by over {LIM} mm3: {len(rows)}')
for d, (a, b), lab in rows:
    print(f'  {d:8.1f}  {a} / {b}  (at rest {rest.get((a, b), 0.0):.1f}; {lab})')
sys.exit(1 if rows else 0)        # rev. 0.21a: the build stops on it (Makefile: gen/model/hidden.txt)
