"""rev. 0.27: the gear pairs of the motor, the governor and the winding: do the teeth run clear, how far does the driven wheel turn free
before it is caught, and which way the winding click holds.

Usage: python3 -I tools/inspect/gears.py"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
import parts as PT, geo  # noqa: E402

X = {p.name: p.mesh for p in PT.build(PT.State())}; AX = {n: v[:3] for n, v in PT.drive_axes().items()}
W, R = PT.WINDG, PT.REAR
AX.update({'winding gear': ('x', (R['y'], R['z']), 1.0), 'winding ratchet': ('x', (R['y'], R['z']), 1.0), 'winding pinion': ('x', (W['y'], W['z']), -W['ratio'])})
turn = lambda m, n, g: geo.rotx(m, g, *AX[n][1]) if AX[n][0] == 'x' else geo.roty(m, g, *AX[n][1])
vol = lambda a, b: (a ^ b).volume()
print('пара: наибольшее пересечение зубьев, мм3; свободный поворот ведомого в обе стороны, град (по пяти положениям)')
for a, b in (('barrel gear', 'int1 pinion'), ('int1 gear', 'int2 pinion'), ('bevel gear 24', 'bevel pinion 12'), ('bevel lay 1:1', 'bevel cycle 1:1'),
             ('governor gear', 'governor pinion'), ('winding gear', 'winding pinion')):
    r = []
    for f in (0.0, .21, .43, .67, .89):
        t = f * 30.0 / abs(AX[b][2]); A, B = turn(X[a], a, -t * AX[a][2]), turn(X[b], b, -t * AX[b][2]); v0 = vol(A, B)
        free = lambda s: next((k * .25 for k in range(1, 60) if vol(A, turn(B, b, s * k * .25)) > .02 + v0), None)
        r.append((v0, free(1), free(-1)))
    print(f'  {a} — {b}: {max(x[0] for x in r):.3f}; {[x[1:] for x in r]}')
for s, w in ((-1, 'в сторону завода'), (1, 'назад, как тянет пружина')):
    print(f'храповик {w}: пересечение с собачкой через 0,5; 1; 2 градуса', [round(vol(turn(X['winding ratchet'], 'winding ratchet', s * g), X['winding click']), 2) for g in (.5, 1, 2)])
