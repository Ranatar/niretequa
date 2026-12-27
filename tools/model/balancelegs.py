"""rev. 0.21: the legs of the shuttle's balance spring (links.LIFT_BAL), laid by hand into data/spring_legs.json: the planner of
springlegs.py takes the shortest way, here the legs need an arm (193 N mm: 8 N at 24 mm on the fork, 12 N at 16 mm on the bracket).

    python3 tools/model/balancelegs.py"""
import sys, os, json, math
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: F401
import numpy as np
import parts as PT, links as LK, springlegs as SL, params as P

HOLE = (-126.0, 0.0)          # in the fork's rear arm: x, z over the pivot


def main():
    SL.OFF[0] = True
    by = {p.name: p for p in PT.build(PT.State())}
    SL.OFF[0] = False
    n = 'lift balance spring'; ax, c, L, R = SL.tube(by[n].mesh); d = LK.LIFT_BAL['d']; r = LK.LIFT_BAL['D'] / 2
    zp = PT.FORK_Z + 2; y0, y1 = c[1] - L / 2 + d / 2, c[1] + L / 2 - d / 2
    e = HOLE[0] + 150.0; b = math.acos(r / e)
    fork = [[-150.0 + r * math.cos(b), y1, zp + r * math.sin(b)], [HOLE[0], y1, zp + HOLE[1]], [HOLE[0], P.AXIS_Y + 11.0, zp + HOLE[1]]]
    zf = PT.Z_B0 + 3.5
    fix = [[-150.0 - r, y0, zp], [-150.0 - r, y0, zf], [-150.0 - r, P.AXIS_Y + 7.6, zf]]
    legs = []
    for to, pts in (('lift fork arm +1', fork), ('lift fork', fork), ('lift fork bracket', fix)):
        a, rad = SL._angle(c, c, ax, by[to].mesh)
        legs.append(dict(to=to, pts=[[round(float(x), 3) for x in p] for p in pts], ang=round(a, 6), rad=round(rad, 3)))
    D = SL.load(); D[n] = dict(d=d, c=[round(float(x), 4) for x in c], legs=legs, hand=True)
    json.dump(D, open(SL.DATA, 'w'), indent=1)
    print(legs)


if __name__ == '__main__':
    main()
