"""rev. 0.27: the reset of the memory -- how frame R lifts the pawls of B, C and H, once, on its way down.

Until 0.27 the finger on tube R stood 12 mm under the lifter and swung away from it, and the wire to H ran 5 mm past H's lifter
(tools/model/driven.py found both). Frame R turns tube R by 15 deg over its first 4 mm (a spring on the tube keeps the roller on the
beam); the finger on the tube goes toward -Y. A dog hangs from the lifter's ear in its way: the finger pushes it, the ear turns
the lifter, the bar lifts the pawls; the dog rises as it goes and the finger, sinking, slips out under it after some 3 mm of the
frame's travel: the pawls fall back before the letter's own code is read. On the way back the finger swings the dog aside (it
hangs on a pin and has its stop on one side only), so a released key does not wipe what its letter has just written.
The ear also pulls the wire to H's lifter.

Angles in deg; the plane is (y, z) about tube R's axis; `turn` is the tube's turn from rest, the results are the lifter's."""
import math
from functools import lru_cache

PIV = (9.0, 48.0)                 # the pawl shaft, the lifter turns on it
FING = dict(w=4.0, L=30.5)        # the finger: straight up at rest
DOG = dict(y=-3.4, t=2.0, z=33.6, tip=26.0, top=37.2)      # the dog: its hinge (y, z), thickness, ends
FREE = 1.0                        # the lifter's turn before its bar meets the pawls
WIRE = (0.4, 38.0)                # the nipple of H's wire in the ear


def _geo():
    from shapely.geometry import box as bx
    f = bx(-FING['w'] / 2, 0.0, FING['w'] / 2, FING['L'])
    d = bx(DOG['y'] - DOG['t'] / 2, DOG['tip'], DOG['y'] + DOG['t'] / 2, DOG['top'])
    return f, d


@lru_cache(maxsize=None)
def push(turn):
    """the lifter's turn with tube R turned by `turn` on the way down (0 before the finger comes and after it has gone by)"""
    from shapely import affinity as af
    f, d = _geo()
    f = af.rotate(f, turn, origin=(0, 0))
    if turn <= 0 or turn > passes():
        return 0.0
    lo, hi = 0.0, 60.0
    if f.distance(d) > 0.0:
        return 0.0
    for _ in range(45):
        m = 0.5 * (lo + hi)
        if f.intersection(af.rotate(d, -m, origin=PIV)).area > 1e-7:
            lo = m
        else:
            hi = m
    return hi


@lru_cache(maxsize=1)
def passes():
    """tube R's turn at which the finger lets the dog go: beyond it a small further turn would throw the lifter instead of push it"""
    from shapely import affinity as af
    f, d = _geo(); last = 0.0; t = 0.0
    while t < 40.0:
        t += 0.05; g = af.rotate(f, t, origin=(0, 0)); b = last
        while g.intersection(af.rotate(d, -b, origin=PIV)).area > 1e-7:
            b += 0.02
            if b - last > 3.0:
                return t - 0.05
        if t > 6.0 and g.distance(af.rotate(d, -(b - 0.3), origin=PIV)) > 0.02 and b > 1.0:
            return t - 0.05
        last = b
    return t


@lru_cache(maxsize=None)
def aside(turn):
    """the dog's swing on its hinge (deg) as the finger goes back under it, the lifter at rest"""
    from shapely import affinity as af
    f, d = _geo()
    f = af.rotate(f, turn, origin=(0, 0))
    h = (DOG['y'], DOG['z'])
    if f.intersection(d).area <= 1e-7:
        return 0.0
    for i in range(1, 400):
        if f.intersection(af.rotate(d, 0.25 * i, origin=h)).area <= 1e-7:
            return 0.25 * i
    raise RuntimeError('the dog cannot get out of the finger\'s way')


if __name__ == '__main__':
    import os, sys
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: F401
    import links as LK
    print('passes at', round(passes(), 2), 'deg')
    for s in [0.25 * i for i in range(17)]:
        t = LK.follower_angle(s) - LK.THETA0
        print(s, round(t, 2), 'lifter', round(push(round(t, 6)), 2), 'dog back', aside(t))
