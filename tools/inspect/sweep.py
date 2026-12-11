"""rev. 0.16f: chosen parts against all others over sets of the machine's states, for checking a new or moved part
before the full build (minutes instead of hours). A pair is reported once, with the state where it first shows and
the overlap (mm3); pairs allowed by tools/model/checks.py (ALLOW) are dropped unless --raw.

  machine  rest; the cycle at 0..230 deg for three targets; the return lever (0.3, 0.7, 1); the carriage released;
           the read and hammer locks in; the escapement stop U at both ends (33 states)
  feel     the reading head: shuttle position x row x feelers out (none, all full, all 3 mm), and the head's swing
           out of the ring (41 states)
For a broader sample of the cycle, keys, slide and carriage -- tools/physics/quickcheck.py.

Usage: python3 -I tools/inspect/sweep.py REGEX [--set machine|feel|all] [--raw]
  REGEX  a Python regular expression on part names, e.g. 'carriage motor|carriage drive spring'"""
import os, re, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
import parts as PT, params as P, checks, scenarios as SC  # noqa: E402


def machine_states():
    out = [('rest', PT.State())]
    for a in (0, 60, 90, 105, 120, 150, 190, 230):
        for m, r in ((0, 0), (10, 7), (5, 3)):
            out.append((f'cycle {a} {m}/{r}', SC.cycle_state(float(a), m, r)))
    for kw in (dict(ret_lever=0.3), dict(ret_lever=0.7), dict(ret_lever=1.0), dict(car_release=1.0),
               dict(lock_read=1.0), dict(lock_hammer=1.0), dict(pm_u=-1), dict(pm_u=1)):
        out.append((str(kw), PT.State(**kw)))
    return out


def feel_states():
    out = []
    full = {c: P.READ_TRAVEL for c in P.READ_CH}
    for pos in (0.0, 5.0, 10.0):
        for row in (-1.0, 0.0, 3.5, 7.0):
            for name, fe in (('in', {}), ('full', full), ('3mm', {c: 3.0 for c in P.READ_CH})):
                out.append((f'pos {pos:g} row {row:g} feelers {name}', dict(pos=pos, row=row, feel=fe)))
    for hs in (0.1, 0.25, 0.5, 0.75, 1.0):
        out.append((f'head swing {hs}', dict(head_swing=hs, row=-1.0)))
    return [(lab, PT.State(**kw)) for lab, kw in out]


def main():
    args = sys.argv[1:]
    if not args or args[0].startswith('--'):
        sys.exit(__doc__)
    pat = re.compile(args[0])
    which = args[args.index('--set') + 1] if '--set' in args else 'machine'
    raw = '--raw' in args
    states = (machine_states() if which in ('machine', 'all') else []) + (feel_states() if which in ('feel', 'all') else [])
    t, seen, ntarget = time.time(), {}, 0
    for lab, st in states:
        ps = PT.build(st)
        targets = [p for p in ps if pat.search(p.name)]
        ntarget = max(ntarget, len(targets))
        for a in targets:
            ba = a.mesh.bounding_box()
            for q in ps:
                if q is a:
                    continue
                bq = q.mesh.bounding_box()
                if not all(bq[i] < ba[i + 3] + 0.05 and bq[i + 3] > ba[i] - 0.05 for i in range(3)):
                    continue
                if not raw and checks.allowed(a.name, q.name):
                    continue
                v = (a.mesh ^ q.mesh).volume()
                if v > 0.01:
                    k = tuple(sorted((a.name, q.name)))
                    if k not in seen or seen[k][1] < v:
                        seen[k] = (lab, round(v, 3))
    for k, (lab, v) in sorted(seen.items()):
        print(f'{k[0]} | {k[1]}: {v} mm3 ({lab})' + ('  [allowed]' if raw and checks.allowed(*k) else ''))
    print(f'{len(states)} states, {ntarget} parts matched, {len(seen)} pairs, {time.time() - t:.0f} s')
    sys.exit(1 if seen and not raw else 0)


if __name__ == '__main__':
    main()
