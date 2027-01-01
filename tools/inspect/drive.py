"""rev. 0.27: who pushes whom. The model moves a part by formula, so it goes where it should even when nothing leads it. This walks the
machine through its motions step by step and sets every moving body into the place it has one step before: what it then runs into
drives it on ('ведёт'); set one step ahead, what it runs into holds it back or is driven by it ('впереди'). Bodies that run into
nothing in either place are the ones to look at: a thread, a clearance or nothing at all.

The build's own test is tools/model/driven.py (a chain of measured contacts from a source to every motion); this one needs no table and
finds what the table does not know yet, but its list is to be read by a person: 0.02 mm3 is its threshold, and a pin with
0.05 mm of play in its slot does not reach it.

Usage: python3 -I tools/inspect/drive.py controls|cycle|keys [--all]      (10, 25 and 30 min; run one at a time: up to 3 GB)
  controls  frames, memories, stops, escapement, the return lever, the shift, the spaces, the bell, the locks
  cycle     three cycles by 5 deg;  keys: every key
  --all     every body with what leads it, not only the ones nothing leads"""
import os, sys, re, json, math, collections
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
import numpy as np
import parts as PT, params as P, scenarios as SC, escape as E  # noqa: E402

SOFT = re.compile(r'\bcord\b(?! (hanger|frame))|spring|wire anchor|wire end|sheath |^ribbon$|^paper$|tape$|tape return')
if len(sys.argv) < 2 or sys.argv[1] not in ('controls', 'cycle', 'keys'):
    sys.exit(__doc__)
S = json.load(open(os.path.join(paths.GEN, 'physics', 'stage1.json'))); body = {n: x['body'] for x in S['mobility'] for n in x['parts']}
runs = []; st = PT.State; r = lambda n: [i / n for i in range(n + 1)]


def key(k, f):
    return st(pressed={k['n']: f}, frames={b: v * f for b, v in SC.key_frames(k, 0).items()})


if sys.argv[1] == 'keys':
    runs = [(f"key {k['id']}", [key(k, f) for f in (0., .1, .45, .55, .9, 1.)]) for k in PT.key_list()]
elif sys.argv[1] == 'cycle':
    runs = [(f'cycle {c}', [SC.cycle_state(float(a), *c) for a in range(0, 361, 5)]) for c in ((9, 6), (0, 7), (4, 5))]
else:
    T = E.R_PIN * math.radians(6.0) if hasattr(E, 'R_PIN') else 5.053 * math.radians(6.0); c0 = P.CAR_X_START - 60 * T; M = P.MARK_REF_U
    back = lambda s: c0 + 5.053 * math.radians(max(0.0, E.b_angle(s) - E.B_CATCH))
    A = lambda n, L: runs.append((n, L))
    A('R', [st(frames={'R': 16 * f}) for f in r(40)]); A('N', [st(frames={'N': 2 * f}) for f in r(8)])
    A('O', [st(frames={'O': 16 * f}, slide_u=M * f) for f in r(10)]); A('O, B = 4', [st(frames={'O': 16 * f}, mem={'B': 4.0}, slide_u=(M + 4) * f) for f in r(10)])
    A('O, N, C = 9', [st(frames={'O': 16 * f, 'N': 16 * f}, mem={'C': 9.0}, slide_u=(M + 9) * f) for f in r(10)])
    A('O, H = 10', [st(frames={'O': 16. * f}, mem={'H': 10.0}, slide_u=M * f) for f in r(10)])
    A('H', [st(frames={'H': float(h)}, mem={'H': float(h)}) for h in range(11)])
    A('B', [st(mem={'B': float(v)}) for v in range(10)]); A('C', [st(mem={'C': float(v)}) for v in range(10)])
    A('W', [st(car=c0, frames={'W': float(v)}) for v in range(13)]); A('Wr', [st(frames={'Wr': v * .5}) for v in range(12)])
    A('U', [st(car=c0, frames={'W': 6.}, u_in=v) for v in (False, True)]); A('±u', [st(car=c0, frames={'W': 6.}, pm_u=v) for v in (-1, 0, 1)])
    A('каретка', [st(car=c0 + v * T / 4) for v in range(9)]); A('подача', [st(car=c0 + v * T, u_in=True, m_couple=True, esc_mem=v) for v in range(9)])
    A('сброс M', [st(car=c0, esc_mem=6, m_reset=f) for f in r(4)]); A('собачка', [st(car=c0, dog_out=f) for f in r(4)]); A('освобождение', [st(car=c0, car_release=f) for f in r(4)])
    A('забой', [st(car=c0 + 5.053 * math.radians(max(0., E.BKSP_DEG * f - E.B_CATCH)), pressed={46: f}) for f in r(10)])
    A('назад', [st(car=back(st(pressed={47: f}, esc_mem=8)), pressed={47: f}, esc_mem=8) for f in r(10)])
    A('регистр', [st(tier=f, pressed={-5: f}) for f in r(4)]); A('пробел 4u', [st(pressed={-1: f}, lock_read=f, lock_hammer=f) for f in r(5)])
    A('пробел 6u', [st(pressed={44: f}, lock_read=f, lock_hammer=f) for f in r(5)])
    for n in (1, 2):
        A(f'возврат {n}', [st(ret_lever=f, line_space=float(n)) for f in r(10)])
    A('интервал', [st(line_space=v) for v in (0, 1, 1.5, 2)]); A('правое поле', [st(car=c) for c in np.linspace(P.CAR_X_END, P.CAR_X_END + 12, 13)])
    A('звонок', [st(car=c) for c in np.linspace(P.CAR_X_END + 28, P.CAR_X_END + 43, 31)]); A('молоток', [st(hammer=f) for f in r(6)])
led = collections.defaultdict(lambda: (set(), set())); moved = {}
for tag, L in runs:
    B = {}
    for k in range(len(L)):
        for q in (k - 1, k, k + 1):
            if 0 <= q < len(L) and q not in B:
                B[q] = {p.name: p.mesh for p in PT.build(L[q]) if p.kind != 'ref'}
        B.pop(k - 2, None); now = B[k]; names = list(now); bb = np.array([now[n].bounding_box() for n in names]); at = dict(zip(names, bb))
        go = {n for q in (k - 1, k + 1) if q in B for n in names if n in B[q] and np.abs(np.array(B[q][n].bounding_box()) - at[n]).max() > .02}
        for q, side in ((k - 1, 0), (k + 1, 1)):
            for n in go if q in B else ():
                if n not in B[q] or SOFT.search(n):
                    continue
                m = B[q][n]; b = np.array(m.bounding_box()); d = float(np.abs(b - at[n]).max())
                if d < .02:
                    continue
                g = body.get(n, n); x = moved.setdefault(g, [0.0, set(), []]); x[0] = max(x[0], d); x[1].add(n)
                if tag not in x[2]:
                    x[2].append(tag)
                for j in np.nonzero((bb[:, :3] < b[3:]).all(1) & (bb[:, 3:] > b[:3]).all(1))[0]:
                    o = names[j]
                    if o == n or body.get(o, o) == g or SOFT.search(o) or o not in go or o in led[g][side]:
                        continue
                    v = (m ^ now[o]).volume()
                    if v > .02 and v - (now[n] ^ now[o]).volume() > .02:
                        led[g][side].add(o)
    print('пройдено:', tag, file=sys.stderr, flush=True)
none = [g for g in moved if not led[g][0] and not led[g][1]]
print(f'тел в движении {len(moved)}, ни с чем не встречаются {len(none)}')
for g in sorted(moved if '--all' in sys.argv else none, key=lambda g: sorted(moved[g][1])[0]):
    d, n, t = moved[g]
    print(f'{d:6.2f} мм  {sorted(n)[0]} (деталей {len(n)}); {", ".join(t[:4])}; ведёт: {sorted(led[g][0])[:4]}; впереди: {sorted(led[g][1])[:4]}')
