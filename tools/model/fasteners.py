"""rev. 0.16b: every fastener of the machine built as parts: screws, threaded inserts, nuts, T-nuts in the profiles'
slots, set screws. Until 0.16b the registry of joints (data/joints.json) only named them ("M3 into an insert",
"M5 with a T-nut", "fastener not named"); the model had neither the screws nor their holes.

The plan (python3 -I tools/model/fasteners.py -> data/fasteners.json, read by parts.py at every build):
for every fixed joint the registry gives (rigid, described or missing; not the case's panel seams -- see CASE), the
patch where the two parts bear on each other is sampled, its normal found, and screws are set along that normal:
* through the part on the head's side (a clearance hole with a wall of 0.8 mm round it), into the other:
  - 'insert': a brass insert in a printed part (M3: 4.0 x 5 mm bore, a wall of 1.2 mm round it; M2: 3.2 x 4),
  - 'tap': a thread in a metal part (at least 1.5 d of metal),
  - 'nut': through both parts, a nut behind the second (thin parts, or a printed part with no room for an insert),
  - 'tnut': M5 into a T-nut in the slot of a 2020 profile (the screw on the slot's centre line);
* a rod or axle held in a bore: a set screw M3 radially through the holder's wall onto the rod ('grub');
* the head needs room: a cylinder of its size and 1 mm more over the head, free of every other part at rest and of
  the moving parts' reach (a turning part's disc, the shift's 5 mm, the frames' 16 mm down, 3 mm round the rest);
* one screw, or two as far apart as the patch allows (two if it is 4 heads long);
* the length from the standard row (DIN 912 / ISO 4762 heads; 4 .. 50 mm).
The base plate's screws (feet.py) are built here too: countersunk M3 x 8 from under the plywood into M3 x 4 inserts.
A joint where nothing fits is listed (report) and handled by hand in MANUAL.
The holes are cut by bores.py: a screw, an insert, a nut sits in its parts and is cut out of them (its own shape:
the thread and the clearance are not drawn)."""
import os, sys, json, math
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
DATA = os.path.join(ROOT, 'data', 'fasteners.json')
JOINTS = os.path.join(ROOT, 'data', 'joints.json')

# size: d, head d, head h, clearance r, insert outer r, insert length, nut across flats, nut h
SIZE = {'M2': dict(d=2.0, dk=3.8, k=2.0, rc=1.2, ri=1.6, li=4.0, s=4.0, m=1.6),
        'M3': dict(d=3.0, dk=5.5, k=3.0, rc=1.7, ri=2.0, li=5.0, s=5.5, m=2.4),
        'M4': dict(d=4.0, dk=7.0, k=2.8, rc=2.25, ri=2.8, li=6.0, s=7.0, m=3.2),       # rev. 0.18e: DIN 7984 (a low head)
        'M5': dict(d=5.0, dk=8.5, k=5.0, rc=2.75, ri=3.2, li=7.0, s=8.0, m=4.0),
        'ST2.2': dict(d=1.8, dk=4.2, k=1.3, rc=1.2, ri=0, li=0, s=0, m=0)}
LENGTHS = [4, 5, 6, 8, 10, 12, 14, 16, 18, 20, 25, 30, 35, 40, 45, 50]
WALL_A, WALL_B = 0.8, 1.2
TNUT = dict(w_lip=9.6, w_bot=6.4, d0=1.9, d1=4.2, L=10.0)       # a T-nut in the 2020 slot's cavity (parts.slot_cavity)
MARGIN = 3.0
METAL = ('сталь', 'алюмин', 'Д16Т', 'латунь', 'бронза')
CASE_SEAM = 'шов панелей'
RAILS_RE = 'rail MGN12'
import re
ROD = re.compile(r'(axle|shaft|\bpin\b|\brod\b|\baxis\b|arbor|spindle)')
sys.path[:0] = [HERE, os.path.join(ROOT, 'tools')]           # (the tables below read the machine's numbers)


def _cam_grub(cam, x, ang, r_out, li, L, r=3.2):
    """a set screw through a boss of a cam onto the cycle shaft (y 3, z 22.5, r 4), its insert's mouth r_out from the axis"""
    u = [0.0, math.cos(math.radians(ang)), math.sin(math.radians(ang))]
    at = lambda r: [x, 3.0 + r * u[1], 22.5 + r * u[2]]
    return dict(type='grub', size='M3', p=at(4.0 + L), d=[0.0, -u[1], -u[2]], L=L, a=cam, b='cycle shaft',
                ears=[(cam, ['col', at(4.02), at(r_out - 0.02), r])], q=at(r_out), li=li)


def _ring(r, k, n, y0=-265.0, z0=65.0):
    """the k-th of n points round the barrel's axis"""
    w = 2 * math.pi * (k + 0.5) / n
    return [y0 + r * math.cos(w), z0 + r * math.sin(w)]


def _keeper_screws():
    import params as P
    z = 135.3                                            # the keeper's top at rest
    return [dict(type='pt', size='M2', p=[0.0, P.AXIS_Y + s_ * 13.6, z], d=[0.0, 0.0, -1.0], L=4, tA=1.5, csk=True, ears=[],
                 a='lift collar keeper', b='shuttle') for s_ in (-1, 1)]


REAR_C, CRANK_C = (-85.4371, 77.537), (-115.0, 111.464)          # rev. 0.19: parts.REAR, parts.WINDG


MANUAL = {
    # rev. 0.18g: the brake plate of the governor: the plan's boss stood in the way of the flying weights (their motion was in
    # no scenario): 5.5 mm lower
    ('selector post +1', 'governor brake plate'): [dict(type='insert', size='M3', p=[163.0, 23.9124, 6.3], d=[1.0, 0.0, 0.0], L=8, q=[167.5, 23.9124, 6.3], li=5.0,
                                                        tA=4.5, tB=1.3, csk=False, a='selector post +1', b='governor brake plate',
                                                        ears=[('selector post +1', ['col', [163.0, 23.9124, 6.3], [167.48, 23.9124, 6.3], 2.5]),
                                                              ('governor brake plate', ['col', [167.52, 23.9124, 6.3], [173.3, 23.9124, 6.3], 3.2])])],
    # rev. 0.18g: set screws the document named and nobody had built (the registry took these cams for deformable): as
    # escG's, each where the rim is high over the boss; the ribbon's under its low rim, an M3 x 4
    ('cam read', 'cycle shaft'): [_cam_grub('cam read', 60.0, 180.0, 12.9, 5.0, 8)],
    ('cam escR', 'cycle shaft'): [_cam_grub('cam escR', 34.0, 330.0, 12.9, 5.0, 8)],
    ('cam ribbon', 'cycle shaft'): [_cam_grub('cam ribbon', 160.0, 180.0, 8.6, 4.0, 4, 2.6)],
    # the detent's and the hammer's cams lie face to face with the steel cam of the rotation: two M2 x 14 through both into
    # its thread (their phases are locked with it)
    ('cam hammer', 'cam rotate'): [dict(type='tap', size='M2', p=[152.5, 3.0, 22.5 + s_ * 6.5], d=[-1.0, 0.0, 0.0], L=14, tA=10.0, tB=4.0, csk=True, ears=[],
                                        a='cam hammer', b='cam rotate', through=['cam detent']) for s_ in (-1, 1)],
    # the barrel's bottom to its gear (28 N on a screw at the spring's full 6.8 N m), heads sunk flush inside; its lid
    ('spring barrel', 'barrel gear'): [dict(type='insert', size='M3', p=[190.5] + _ring(40.0, k_, 6), d=[-1.0, 0.0, 0.0], L=8,
                                            q=[188.0] + _ring(40.0, k_, 6), li=5.0, tA=2.5, tB=10.0, csk=True, ears=[],
                                            a='spring barrel', b='barrel gear') for k_ in range(6)],
    ('spring barrel lid', 'spring barrel'): [dict(type='pt', size='M2', p=[226.0] + _ring(59.0, k_, 6), d=[-1.0, 0.0, 0.0], L=10, tA=2.5, csk=True, ears=[],
                                                  a='spring barrel lid', b='spring barrel') for k_ in range(6)],
    # rev. 0.21: the lift fork's steel arms on its hub, inserts in the hub's side pieces; in front through the comb's foot too
    ('lift fork arm +1', 'lift fork'): [dict(type='insert', size='M3', p=[x_, -43.8, 127.0527], d=[0.0, -1.0, 0.0], L=6, q=[x_, -45.8, 127.0527], li=4.0, tA=2.0, csk=False, ears=[],
                                             a='lift fork arm +1', b='lift fork') for x_ in (-133.0, -108.0)],
    ('lift fork comb', 'lift fork'): [dict(type='insert', size='M3', p=[x_, -80.4, 127.0527], d=[0.0, 1.0, 0.0], L=8, q=[x_, -75.4, 127.0527], li=4.0, tA=5.0, csk=False, ears=[],
                                           a='lift fork comb', b='lift fork') for x_ in (-133.0, -108.0)],
    # rev. 0.20: the lift collar's keeper on the shuttle's web
    ('lift collar keeper', 'shuttle'): _keeper_screws(),
    # rev. 0.19: the rear barrel (parts.REAR): its lid; its bottom to the winding gear, heads flush inside, threads in the
    # gear; its cheeks to the beams and to their posts, M5 into T-nuts; the crank on its axle
    ('rear barrel lid', 'rear barrel'): [dict(type='pt', size='M2', p=[178.0] + _ring(47.0, k_, 6, *REAR_C), d=[1.0, 0.0, 0.0], L=10, tA=2.5, csk=True, ears=[],
                                              a='rear barrel lid', b='rear barrel') for k_ in range(6)],
    ('rear barrel', 'winding gear'): [dict(type='tap', size='M3', p=[225.5] + _ring(27.0, k_, 6, *REAR_C), d=[1.0, 0.0, 0.0], L=8, tA=2.5, tB=6.0, csk=True, ears=[],
                                           a='rear barrel', b='winding gear') for k_ in range(6)],
    **{(b_, 'rear cheek left'): [dict(type='tnut', size='M5', p=[163.5, y_ - s_ * 5.0, 80.0], d=[0.0, s_, 0.0], L=10, q=[163.5, y_, 80.0], ax=[1.0, 0.0, 0.0],
                                      side=[0.0, 0.0, 1.0], tA=5.0, csk=False, ears=[], a='rear cheek left', b=b_)]
       for b_, y_, s_ in (('beam -150', -140.0, -1.0), ('beam -20', -30.0, 1.0))},
    **{(b_, 'rear cheek right'): [dict(type='tnut', size='M5', p=[240.0, y_ - s_ * 5.0, z_], d=[0.0, s_, 0.0], L=10, q=[240.0, y_, z_], ax=[0.0, 0.0, 1.0],
                                       side=[1.0, 0.0, 0.0], tA=5.0, csk=False, ears=[], a='rear cheek right', b=b_) for z_ in (54.0, 80.0)]
       for b_, y_, s_ in (('beam post -150 +1', -140.0, -1.0), ('beam post -20 +1', -30.0, 1.0))},
    ('winding crank', 'winding crank axle'): [dict(type='grub', size='M3', p=[271.0, CRANK_C[0], CRANK_C[1] - 8.0], d=[0.0, 0.0, 1.0], L=4, a='winding crank',
                                                   b='winding crank axle', ears=[], q=[271.0, CRANK_C[0], CRANK_C[1] - 7.98], li=3.0)],
    # rev. 0.16g: the carriage motor's bracket on its post: two M5 into T-nuts in the post's slot, one above the other on
    # the bracket's web (the plan found room for one; with one the bracket is held from turning by friction alone)
    ('carriage motor bracket', 'carriage post lo -1'): [
        dict(type='tnut', size='M5', p=[-227.0, 58.0, zz], d=[-1.0, 0.0, 0.0], L=8, q=[-230.0, 58.0, zz], ax=[0.0, 0.0, 1.0],
             side=[0.0, 1.0, 0.0], tA=3.0, csk=False, ears=[], a='carriage motor bracket', b='carriage post lo -1')
        for zz in (47.0, 36.0)],
    # rev. 0.16c: the return lever's grip, as the registry says it: the arm's end (Д16Т 2 mm, 6 mm wide) lies in the
    # grip's slot; an M3 x 8 from the grip's top in a counterbore (the head inside the grip), through the arm, into an
    # M3 x 4 insert in the grip's lower half (pressed in from below, a floor of 1 mm). The plan cannot find it: the head
    # and the insert are in the same part, the arm between them
    ('return lever', 'return lever grip'): [dict(type='insert', size='M3', p=[-75.0, -110.0, 302.8], d=[0.0, 0.0, -1.0], L=8,
                                                q=[-75.0, -110.0, 299.0], li=4.0, tA=3.2, tB=4.0, csk=False, ears=[],
                                                a='return lever grip', b='return lever')],
    # rev. 0.16d: keepers r4 and l4 of the selector comb: the plan's thread-forming M2 x 6 from below poked 1 mm out of the
    # comb's top and took a column over it -- a column of the comb itself, in the way of rod r4's (l4's) collar when the rod
    # comes in from the front (the order of assembly could not put the rod in). An M2 x 5 ends flush with the comb's top
    # (rev. 0.26: r1, r2 and r4 alike, 3.8 mm beside their rods: the rods moved with the tree's sliders)
    **{(f'selector comb keeper {b_}', 'selector comb'): [dict(type='pt', size='M2', p=[x_ + 3.79, -4.0, 82.0], d=[0.0, 0.0, 1.0], L=5, tA=2.0, csk=False,
                                                              a=f'selector comb keeper {b_}', b='selector comb',
                                                              ears=[[f'selector comb keeper {b_}', ['col', [x_ + 3.79, -4.0, 82.0], [x_ + 3.79, -4.0, 83.98], 2.0]]])]
       for b_, x_ in (('r1', 52.0), ('r2', 70.5), ('r4', 88.0))},
    ('selector comb keeper l4', 'selector comb'): [dict(type='pt', size='M2', p=[-124.09829275770653, -5.521845357321438, 82.0], d=[0.0, 0.0, 1.0],
                                                        L=5, tA=2.0, csk=False, a='selector comb keeper l4', b='selector comb',
                                                        ears=[['selector comb keeper l4', ['col', [-124.09829275770653, -5.521845357321438, 82.0], [-124.09829275770653, -5.521845357321438, 83.98], 2.0]]])],
    # rev. 0.16d: the plate on the tape's carriage MGN7C: two countersunk M2 x 4 in the carriage's -X holes (M2 x 2.5 deep;
    # the +X ones lie under the drive bail's way); the plate's top is 0.3 mm under the detent wheel at the far end
    ('tape slider MGN7C', 'tape clamp'): [dict(type='tap', size='M2', p=[34.5, y_, 119.0], d=[0.0, 0.0, -1.0], L=4, tA=2.0, tB=6.5,
                                               csk=True, ears=[], a='tape clamp', b='tape slider MGN7C') for y_ in (-18.0, -10.0)],
    # rev. 0.16d: the rotate bellcrank's post on its foot (toward -Y): two M2 x 8 from above into the plate's thread
    # (the plan keeps 3 mm off moving parts; bit slider r8's lane is 0.1 mm beside the heads, the bellcrank 0.6 mm,
    # neither comes nearer: the slider runs along Y, the bellcrank turns about X)
    ('U-frame base', 'rotate drive bellcrank post'): [dict(type='tap', size='M2', p=[129.0, y_, 112.0], d=[0.0, 0.0, -1.0], L=8, tA=3.0,
                                                           tB=6.0, csk=False, ears=[], a='rotate drive bellcrank post', b='U-frame base')
                                                      for y_ in (-21.4, -26.2)],
    # rev. 0.16d: the lift bellcrank's bracket under the plate: an M3 x 8 from below through its flange into the plate's
    # thread, 1.9 mm beside the bellcrank's plane (it turns about X); an M2, so that it goes in from below past beam -20
    # (0.3 mm) and the bracket's lug (0.5 mm)
    ('U-frame base', 'lift bellcrank bracket'): [dict(type='tap', size='M2', p=[-128.0, -32.2, 100.0], d=[0.0, 0.0, 1.0], L=8, tA=3.0,
                                                      tB=6.0, csk=False, ears=[], a='lift bellcrank bracket', b='U-frame base')],
    # rev. 0.16d: the ratchet strip of W (with the wire's clamp) on the flat of rod Y: behind the flat the output roller
    # runs over its whole height, so the plan finds no nut's place; left of it the flat has an ear (parts.escape_link):
    # an M2 x 6 from the front through the strip's lug and the ear, the nut behind the ear (over the round rod)
    ('W latch rack', 'escapement rod Y'): [dict(type='nut', size='M2', p=[-177.0, -330.2, 62.85], d=[0.0, 1.0, 0.0], L=6,
                                                 q=[-177.0, -327.2, 62.85], tA=1.5, tB=1.5, csk=False, ears=[],
                                                 a='W latch rack', b='escapement rod Y')],
    # rev. 0.17a: the line space guide's foot on the left end plate: a countersunk M3 (its head flush with the foot) -- the
    # return lever's longer arm (the 2 lines of the spacing selector) sweeps 1.5 mm over the foot
    ('line space guide', 'carriage end plate -1'): [dict(type='pt', size='M3', p=[-30.620458666738948, 26.28156144223366, 345.29998779296875],
                                                         d=[0.0, 0.0, -1.0], L=10, tA=4.3, ears=[], csk=True,
                                                         a='line space guide', b='carriage end plate -1')],
    # rev. 0.17a: the shift cable's bracket: the plan's M3 and its nut sat across the bore of the housing (the housing
    # now goes on through it); an M2 thread-forming from the end plate into the bracket's top, 5.5 mm over the bore
    # rev. 0.18: the escapement switches' cams: the plan's set screw boss ran out to 13.46 mm from the shaft, its corners
    # to 13.84 -- past the cams' high rim (13.5), into the roller (255..262 deg); the boss to 12.9 from the shaft
    ('cam escG', 'cycle shaft'): [dict(type='grub', size='M3', p=[12.0, -9.0, 22.5], d=[0.0, 1.0, 0.0], L=8, a='cam escG', b='cycle shaft',
                                       ears=[('cam escG', ['col', [12.0, -1.02, 22.5], [12.0, -9.88, 22.5], 3.2])], q=[12.0, -9.9, 22.5], li=5.0)],
    ('cam escD', 'cycle shaft'): [dict(type='grub', size='M3', p=[23.0, -9.0, 22.5], d=[0.0, 1.0, 0.0], L=8, a='cam escD', b='cycle shaft',
                                       ears=[('cam escD', ['col', [23.0, -1.02, 22.5], [23.0, -9.88, 22.5], 3.2])], q=[23.0, -9.9, 22.5], li=5.0)],
    # rev. 0.18: the N housing's block (4.5 mm thick now): the plan's insert M3 of 0.17 from the block's ear into the cheek
    ('N wire housing block', 'motor cheek 175'): [dict(type='insert', size='M3', p=[168.5, -310.26, 113.085], d=[1.0, 0.0, 0.0], L=8,
                                                       q=[173.0, -310.26, 113.085], li=5.0, tA=4.5, tB=4.0, csk=False,
                                                       ears=[('motor cheek 175', ['col', [173.02, -310.26, 113.085], [178.8, -310.26, 113.085], 3.2]),
                                                             ('N wire housing block', ['lug', [172.98, -301.44, 109.43], [172.98, -310.26, 113.085], [1.0, 0.0, 0.0], 3.55, 3.5])],
                                                       a='N wire housing block', b='motor cheek 175')],
    # rev. 0.18e: the carriage's rods butted against the posts' inner faces and nothing held them: an M4 with a low
    # head from outside through the post (across its slots and core) into a thread in the rod's end, a DIN 9021 washer
    # on the outer slot's lips (the head 1.2 mm short of the case's side wall; the upper ones' heads in a pocket of the
    # pillar over the post, reached through a hole 13 mm in the pillar's outer wall: the screw goes in after the pillar)
    **{(f'carriage post {lv} {sx:+d}', f'carriage rod {lv}'): [dict(type='tap', size='M4', p=[sx * 251.0, y_, z_], d=[-float(sx), 0.0, 0.0],
                                                                     L=30, tA=21.0, tB=9.0, ears=[], csk=False, washer=[sx * 250.0, y_, z_],
                                                                     a=f'carriage post {lv} {sx:+d}', b=f'carriage rod {lv}',
                                                                     **({'through': [f'case pillar {sx:+d}']} if lv == 'hi' else {}))]
       for lv, y_, z_ in (('hi', 98.0, 262.0), ('lo', 58.0, 92.0)) for sx in (-1, 1)},
    ('carriage end plate -1', 'shift cable bracket'): [dict(type='pt', size='M2', p=[-33.0, 28.18, 308.04], d=[1.0, 0.0, 0.0], L=10, tA=6.0,
                                                            ears=[], csk=False, a='carriage end plate -1', b='shift cable bracket')],
}
# rev. 0.26: the selection unit's plates under their covers and the brackets of the bails and the fulcrum slides: all from above into
# the U-frame's plate, the heads where no slider, lever or bail passes
def _tap(a, p, size='M3', L=8, tA=3.0, **kw):
    return dict(type='tap', size=size, p=list(p), d=[0.0, 0.0, -1.0], L=L, tA=tA, tB=round(L - tA, 1), csk=False, ears=[], a=a, b='U-frame base', **kw)


_COV = 113.2                             # the covers' top (parts.COVER_Z)
MANUAL.update({
    ('rotate guide cover', 'U-frame base'): [_tap('rotate guide cover', q, z_, 10, 4.2, through=['rotate guide plate'])
                                             for q, z_ in (((112.0, 14.0, _COV), 'M3'), ((112.0, 0.0, _COV), 'M3'), ((82.9, 0.5, _COV), 'M2'))],
    ('rotate guide plate', 'U-frame base'): [_tap('rotate guide plate', (61.25, -16.2, 112.0), 'M2')],
    ('lift guide cover', 'U-frame base'): [_tap('lift guide cover', (x_, 2.0, _COV), 'M3', 10, 4.2, through=['lift guide plate']) for x_ in (-58.0, -111.0)],
    ('rotate fulcrum bracket', 'U-frame base'): [_tap('rotate fulcrum bracket', (116.5, -23.0, 112.0)), _tap('rotate fulcrum bracket', (117.3, -15.95, 112.0))],
    ('lift fulcrum bracket', 'U-frame base'): [_tap('lift fulcrum bracket', (-57.0, -31.5, 112.0)), _tap('lift fulcrum bracket', (-64.5, -29.5, 112.0))],
    ('rotate bail post 1', 'U-frame base'): [_tap('rotate bail post 1', (58.0, -40.5, 112.0))],
    ('rotate bail post 2', 'U-frame base'): [_tap('rotate bail post 2', (96.5, -40.5, 112.0))],
    ('hammer rod keeper', 'U-frame arm and hammer post'): [dict(type='pt', size='M2', p=[13.0, 75.0 + 15.31019548233616 + s_ * 4.1, 175.0], d=[0.0, 0.0, -1.0], L=5, tA=2.0, tB=3.0,
                                                                 csk=False, ears=[], a='hammer rod keeper', b='U-frame arm and hammer post') for s_ in (-1, 1)],
    ('lift bail post 2', 'U-frame base'): [_tap('lift bail post 2', (-110.5, -30.0, 112.0))],
})
def _plate_screws():
    """rev. 0.26: every code plate hangs on its lever by an M2 thread-forming screw from below, sunk in its boss (the plate had
    its hole and the document its screw: nobody had built it)"""
    import params as P, parts as PT
    return {(f"plate {k['id']}", f"lever {k['id']}"): [dict(type='pt', size='M2', p=[float(k['lx']), PT.plate_screw_y(k), P.LEVER_Z0 - 3.0], d=[0.0, 0.0, 1.0], L=8, tA=3.0, tB=5.0,
                                                            csk=False, ears=[], a=f"plate {k['id']}", b=f"lever {k['id']}")] for k in PT.key_list() if PT.plate_lugs(k)}


# rev. 0.18e: joints of the case the plan never reached (it came before the bay's hood was one piece and before the
# device's relief was an insert): the hood's roof to the back strips of the deck by seam strips under the seam (as
# every seam of the deck), the relief on its ledge by four thread-forming M2 x 4 from below (1.2 mm of ledge, 2.8 into
# the relief's 4.1 mm field)
def _strip(name, a, b, x, y_seam, ya, yb, z_deck=137.0):
    z1 = z_deck - 6.02
    return dict(name=name, a=a, b=b, kind='strip', box=[x - 6.0, x + 6.0, y_seam - 13.0, y_seam + 13.0, z1 - 3.0, z1], w=[0.0, 0.0, -1.0],
                screws=[dict(type='insert', size='M3', p=[x, yy, z1 - 3.0], d=[0.0, 0.0, 1.0], L=8, q=[x, yy, z1], li=5.0, tA=3.0, tB=9.02,
                             ears=[[nm, 'col', [x, yy, z_deck + 0.5], [x, yy, z1 + 0.02], 3.4]], csk=False, a=name, b=nm)
                        for yy, nm in ((ya, a), (yb, b))])


MANUAL_PLATES = [_strip('case seam plate 070', 'case top back -1', 'case bay hood', -25.0, 131.0, 124.0, 138.0),
                 _strip('case seam plate 071', 'case top back +1', 'case bay hood', 25.0, 131.0, 124.0, 138.0)]
MANUAL[('case top tower -1', 'case device relief')] = [
    dict(type='pt', size='M2', p=[-201.0 + dx, -300.5 + dy, 135.8], d=[0.0, 0.0, 1.0], L=4, tA=1.2, ears=[], csk=False,
         a='case top tower -1', b='case device relief') for dx in (-27.0, 27.0) for dy in (-27.0, 27.0)]
CK_VERSION = '1'          # change it when the plan's rules change: the checkpoint is not used then
WHY = []
BLK = []
HOST = {}
ONLY = [x for x in os.environ.get('TPM_FAST_ONLY', '').split(',') if x]


def label(e):
    """the registry's name of a fastener entry"""
    t, z = e['type'], e['size']
    return {'insert': f'screw {z} + insert', 'tap': f'screw {z}', 'nut': f'screw {z} + nut', 'tnut': f'screw {z} + T-nut',
            'corner': 'corner bracket + 2 screw M5 + T-nut', 'csk': f'screw {z} + insert', 'self': 'screw self-tapping 2.2',
            'grub': f'setscrew {z}', 'pt': f'screw {z} thread-forming', 'pin': 'pin', 'clamp': f'screw {z} + washer'}.get(t, t)


def std_len(L):
    for x in LENGTHS:
        if x >= L - 0.25:
            return x
    return int(math.ceil(L / 5.0) * 5)


def load():
    if os.environ.get('TPM_NO_FASTENERS') == '1' or not os.path.exists(DATA):
        return {}
    return snap_plan(json.load(open(DATA, encoding='utf-8')))


# rev. 0.18f: the points of the plan come from meshes (float32), the parts' planes from numbers (float64): a head's seat
# 1e-5 mm off its part's face left rings of micro edges in the hole. The points lie on a grid of 1e-4 mm: well over the
# float32 noise at 400 mm, far under any size
def _snap(v):
    if isinstance(v, (list, tuple)):
        return [_snap(x) for x in v]
    return round(v, 4) + 0.0 if isinstance(v, float) else v


def snap_plan(F):
    for e in F.get('fasteners', []):
        for s in [e] + e.get('screws', []):
            for k in ('p', 'q', 'washer', 'ears'):
                if k in s:
                    s[k] = _snap(s[k])
    return F


def save(F):
    json.dump(snap_plan(F), open(DATA, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)


# ------------------------------------------------------------------ geometry of a fastener
def _frame(d):
    d = np.asarray(d, float); d = d / np.linalg.norm(d)
    e1 = np.cross(d, [1, 0, 0] if abs(d[0]) < 0.9 else [0, 1, 0]); e1 /= np.linalg.norm(e1)
    return d, e1, np.cross(d, e1)


def screw_mesh(p, d, size, L, csk=False, core=1.0):
    """a screw whose head bears at p and whose shank goes L mm along d (core: the shank's diameter over d)"""
    from geo import cyl
    S = SIZE[size]; d = np.asarray(d, float); p = np.asarray(p, float)
    shank = cyl(tuple(p - 0.01 * d), tuple(p + L * d), core * S['d'] / 2, 16)
    if csk:                         # countersunk: the head inside the plate's countersink, its top flush with p
        head = cyl(tuple(p), tuple(p + (S['dk'] / 2 - S['d'] / 2) * d), S['dk'] / 2, 24, r1=S['d'] / 2)
    else:
        head = cyl(tuple(p - S['k'] * d), tuple(p), S['dk'] / 2, 24)
    return shank + head


RIGID_REMODELED = {frozenset(x) for x in (('pulley and detent wheel', 'shaft'), ('pulley and detent wheel', 'guide rod'),
                                            ('carriage end plate -1', 'paper guide cheek -1'), ('carriage end plate +1', 'paper guide cheek +1'),
                                            ('paper guide', 'paper guide cheek -1'), ('paper guide', 'paper guide cheek +1'),
                                            ('U-frame base', 'rotate guide plate'))}

# rev. 0.16d: the screws' drives, so that a screw reads as a screw: M2, M3 and the self-tapping 2.2 a straight slot (DIN 84,
# DIN 963), across the head's edge, seen from the side too; M5 a hex socket (ISO 4762, ISO 10642); the set screws a hex
# socket (ISO 4026). Only the part's own shape: the cut in the parts it sits in keeps the plain head (Part.cut)
SLOT = {'M2': (0.5, 0.6, 0.45), 'M3': (0.8, 0.85, 0.6), 'ST2.2': (0.6, 0.5, 0.5)}      # width, depth (cheese, countersunk)
HEXS = {('M5', False): (4.0, 2.5), ('M5', True): (3.0, 2.0), ('M2', 'grub'): (0.9, 0.9), ('M3', 'grub'): (1.5, 1.4),
        ('M5', 'grub'): (2.5, 2.0), ('M4', False): (3.0, 1.8)}     # rev. 0.18e: DIN 7984 M4 -- hex key 3, 1.8 deep


def drive_recess(p, d, size, csk=False, grub=False):
    """the drive cut into a screw's head (or a set screw's end): p the head's bearing point (a set screw's outer end), d
    along the shank"""
    import geo
    S = SIZE[size]
    d, e1, e2 = _frame(d)
    p = np.asarray(p, float)
    top = p if (csk or grub) else p - S['k'] * d
    if grub or size in ('M5', 'M4'):
        sx, t = HEXS[(size, 'grub' if grub else bool(csk))]
        R = sx / math.sqrt(3)
        ring = [top - 0.05 * d + R * (math.cos(a) * e1 + math.sin(a) * e2) for a in np.radians(np.arange(0, 360, 60))]
        return geo.Manifold.hull_points([tuple(q) for q in ring + [q + (t + 0.05) * d for q in ring]])
    w, tc, tk = SLOT[size]
    t = tk if csk else tc
    hl = S['dk'] / 2 + 0.3
    pts = [top + sa * hl * e1 + sb * w / 2 * e2 + z * d for sa in (-1, 1) for sb in (-1, 1) for z in (-0.05, t)]
    return geo.Manifold.hull_points([tuple(q) for q in pts])


def recess_of(entry, nm):
    """the drive of fastener part nm (a screw or a set screw of entry), or None"""
    kind = nm.split()[0]
    if kind not in ('screw', 'grub'):
        return None
    e = entry
    if entry['type'] == 'corner':
        e = dict(entry['screws'][int(nm.split('/')[1]) - 1]); e['size'] = 'M5'; e['type'] = 'tap'
    size = 'ST2.2' if e['type'] == 'self' else e['size']
    csk = e['type'] in ('csk', 'self') or e.get('csk', False)
    return drive_recess(e['p'], e['d'], size, csk=csk, grub=(kind == 'grub'))


def tube_mesh(p, d, r_out, r_in, L):
    from geo import cyl
    d = np.asarray(d, float); p = np.asarray(p, float)
    return cyl(tuple(p), tuple(p + L * d), r_out, 24) - cyl(tuple(p - d), tuple(p + (L + 1) * d), r_in, 16)


TIP_GAP = 0.5         # mm between a screw's tip and the floor of its insert's pocket
SKIN_THROUGH = 1.0    # a floor thinner than this in a part inside the machine is left out: the pocket goes through


def pocket_mesh(e):
    """rev. 0.18f: the pocket of an insert, cut out of its part: a plain cylinder (cut in the insert's own shape, a tube,
    it left a core that the screw then took off up to its tip), as deep as entry['pocket'] says (pocket_sync); 'mouth'
    (rev. 0.18g): mm of the part's own material outside the insert, open too, or it could not be put in (a cam's rim)"""
    from geo import cyl
    S = SIZE[e['size']]; q = np.asarray(e['q'], float); d = np.asarray(e['d'], float)
    return cyl(tuple(q - e.get('mouth', 0.0) * d), tuple(q + e.get('pocket', e.get('li', S['li'])) * d), S['ri'], 24)


def pocket_sync(res, by):
    """rev. 0.18f: the depth of every insert's pocket (entry['pocket']): the insert's length, or more where the screw's
    tip would stand on the floor (200 of 236 did, to the last hundredth: with any tolerance the screw bottoms before it
    clamps): TIP_GAP past the tip. Where the floor left is a skin thinner than SKIN_THROUGH and the part is not the
    case's (its outside), the pocket goes through, if it opens into free room. The base's inserts sit in feet.py's bores,
    which are deeper than the insert already. by: name -> part, with its bosses. -> [(place, part, depth, 'through'/'')]"""
    from geo import cyl
    out = []
    for i, e in enumerate(res):
        if e['type'] == 'grub' and 'q' in e:
            e.pop('mouth', None)
            S = SIZE[e['size']]; q = np.array(e['q'], float); d = np.array(e['d'], float); h = by.get(e['a'])
            t = [k for k in range(1, 30) if h is not None and
                 ((cyl(tuple(q - 0.1 * k * d), tuple(q - (0.1 * k - 0.1) * d), S['ri'], 24) - cyl(tuple(q - 4 * d), tuple(q + d), S['d'] / 2 + 0.2, 24)) ^ h.mesh).volume() > 1e-3]
            if t:
                e['mouth'] = round(0.1 * max(t) + 0.2, 2)
            continue
        if e['type'] not in ('insert', 'csk') or 'q' not in e:
            continue
        e.pop('pocket', None)
        S = SIZE[e['size']]; li = e.get('li', S['li']); q = np.array(e['q'], float); d = np.array(e['d'], float)
        at = lambda a, b, r=S['ri']: cyl(tuple(q + a * d), tuple(q + b * d), r, 24)
        core = at(0.1, li - 0.1)
        host = max((by[n] for n in (e['a'], e['b']) if n in by), key=lambda p: (core ^ p.mesh).volume(), default=None)
        if host is None or (core ^ host.mesh).volume() < 0.5 * (li - 0.2) * math.pi * S['ri'] ** 2:
            continue                                   # a bore of feet.py
        tip = float((np.array(e['p'], float) + e['L'] * d - q) @ d)
        depth, how = max(li, round(tip + TIP_GAP, 2)), ''
        full = lambda a, b: (at(a, b) ^ host.mesh).volume() / at(a, b).volume()
        if host.group != 'case':
            # the floor: how far the plastic goes on past the pocket, and what is behind it
            t = next((round(0.1 * k, 1) for k in range(1, 40) if full(depth + 0.1 * k - 0.1, depth + 0.1 * k) < 0.02), None)
            if t is not None and t - 0.1 < SKIN_THROUGH:
                behind = at(depth, depth + t + 1.0)
                if not any((behind ^ p.mesh).volume() > 1e-3 for n, p in by.items()
                           if p is not host and not n.endswith(f' {i + 1:04d}') and p.kind != 'ref'):
                    depth, how = round(depth + t + 0.2, 2), 'through'
        if not how and full(li, depth + 0.3) < 0.98 and depth > li:
            how = 'thin'                               # reported: the deeper pocket comes out somewhere
        if depth > li:
            e['pocket'] = depth
            out.append((i + 1, host.name, depth, how))
    return out


def nut_mesh(p, d, size):
    """a hex nut from p along d"""
    import geo
    S = SIZE[size]
    d, e1, e2 = _frame(d); p = np.asarray(p, float)
    R = S['s'] / math.sqrt(3)
    ring = [p + R * (math.cos(a) * e1 + math.sin(a) * e2) for a in np.radians(np.arange(0, 360, 60))]
    pts = ring + [q + S['m'] * d for q in ring]
    hexa = geo.Manifold.hull_points([tuple(q) for q in pts])
    return hexa - geo.cyl(tuple(p - d), tuple(p + (S['m'] + 1) * d), S['d'] / 2, 16)


def tnut_mesh(c_face, d, ax_vec, side_vec, size='M5'):
    """a T-nut in the cavity under the lip: c_face the slot's centre on the profile's face, d into the profile,
    ax_vec along the profile, side_vec across the slot"""
    import geo
    d = np.asarray(d, float); a = np.asarray(ax_vec, float); s = np.asarray(side_vec, float); c = np.asarray(c_face, float)
    pts = []
    for w, dep in ((TNUT['w_lip'], TNUT['d0']), (TNUT['w_bot'], TNUT['d1'])):
        for sa in (-1, 1):
            for ss in (-1, 1):
                pts.append(tuple(c + dep * d + sa * TNUT['L'] / 2 * a + ss * w / 2 * s))
    body = geo.Manifold.hull_points(pts)
    return body - geo.cyl(tuple(c), tuple(c + 6 * d), SIZE[size]['d'] / 2, 16)


CORNER_HOLE = 12.5


def corner_mesh(o, n, m, j):
    """an angle bracket 20x20x20 (die-cast, for 2020): its corner at o, one leg along -n on the face with normal m
    (thickness along m), the other along m on the face with normal -n (thickness along -n); width 18 along j; two
    holes 5.5"""
    import geo
    o, n, m, j = (np.asarray(v, float) for v in (o, n, m, j))
    def slab(u, v, t_dir, lu, lv, t):
        pts = []
        for a in (0, lu):
            for b in (-lv / 2, lv / 2):
                for c in (0, t):
                    pts.append(tuple(o + a * u + b * v + c * t_dir))
        return geo.Manifold.hull_points(pts)
    leg1 = slab(-n, j, m, 20.0, 18.0, 3.0)
    leg2 = slab(m, j, -n, 20.0, 18.0, 3.0)
    # rev. 0.20: the ribs at the two sides, as such brackets have them, and the holes 12.5 from the corner: with one rib in
    # the middle and the holes at 10 neither head could be put in (the rib and the other head stood in its way)
    body = leg1 + leg2
    for bb in ((-9.0, -7.4), (7.4, 9.0)):
        body = body + geo.Manifold.hull_points([tuple(o + 2.5 * m - 2.5 * n + b * j) for b in bb] +
                                               [tuple(o + 2.5 * m - 17 * n + b * j) for b in bb] +
                                               [tuple(o + 17 * m - 2.5 * n + b * j) for b in bb])
    for c, d in ((o - CORNER_HOLE * n, m), (o + CORNER_HOLE * m, -n)):
        body = body - geo.cyl(tuple(c - d), tuple(c + 4 * d), 2.75, 16)
    return body


def ear_mesh(sp):
    """a boss added to a part: ['col', p0, p1, r] a column; ['lug', pa, pb, n, r, t] a flat lug of thickness t from
    the contact plane back along -n, round pa and pb (hull)"""
    from geo import cyl
    import geo
    if sp[0] in ('col', 'cut'):              # rev. 0.20: 'cut' -- the way of a screw's head through its own part
        return cyl(tuple(sp[1]), tuple(sp[2]), sp[3], 24)
    pa, pb, n, r, t = np.array(sp[1]), np.array(sp[2]), np.array(sp[3]), sp[4], sp[5]
    return geo.Manifold.batch_hull([cyl(tuple(q - t * n), tuple(q), r, 24) for q in (pa, pb)])


def parts_of(entry, k):
    """the fastener's parts: [(name suffix, kind of part, bom, mesh, note)]"""
    t, size = entry['type'], entry['size']
    p, d, L = np.array(entry['p']), np.array(entry['d']), entry['L']
    if t == 'corner':
        out = [('bracket', 'corner2020', corner_mesh(entry['o'], entry['n'], entry['m'], entry['j']), 'уголок 20×20 для профиля 2020')]
        for k in (0, 1):
            g = dict(entry['screws'][k]); g['size'] = 'M5'
            out += [(x[0], x[1], x[2], x[3]) for x in parts_of(g, k)]
        return out
    csk = t == 'csk' or entry.get('csk', False)
    if t == 'grub':
        from geo import cyl
        S = SIZE[size]
        out = [('grub', f'grub{size}x{L}', cyl(tuple(p), tuple(p + L * d), S['d'] / 2, 16), f'установочный винт {size}×{L} с плоским концом')]
        if 'q' in entry:
            q = np.array(entry['q'])
            out.append(('insert', f'insert{size}x{int(S["li"])}', tube_mesh(q, d, S['ri'], S['d'] / 2, entry['li']), f'резьбовая вставка {size} под установочный винт'))
        return out
    if t == 'clamp':
        from geo import cyl
        S = SIZE[size]
        w = np.array(entry['washer'])
        return [('screw', f'screwPT{size}x{L}', screw_mesh(p, d, size, L, core=0.8), f'винт для пластика {size}×{L}: прижимает планку шайбой'),
                ('washer', f'washer{size}_DIN9021', tube_mesh(w, -d, 4.5, S['d'] / 2 + 0.1, 0.8), f'шайба {size} увеличенная (DIN 9021, Ø9)')]
    if t == 'pt':
        S = SIZE[size]
        return [('screw', f'screwPT{size}x{L}' + ('csk' if csk else ''), screw_mesh(p, d, size, L, csk=csk, core=0.8),
                 f'винт для пластика {size}×{L}' + (' потайной' if csk else '') + ' (саморез с метрическим шагом; резьба не рисуется: стержень — по внутреннему диаметру)')]
    if t == 'self':
        return [('screw', f'screwST{size}x{L}csk', screw_mesh(p, d, 'ST2.2', L, csk=True), f'саморез для пластика {size}×{L} потайной (резьба не рисуется: стержень — по внутреннему диаметру)')]
    out = [('screw', f'screw{size}x{L}' + ('csk' if csk else ''), screw_mesh(p, d, size, L, csk=csk),
            f'винт {size}×{L}' + (' потайной' if csk else ' с цилиндрической головкой'))]
    S = SIZE[size]
    if t in ('insert', 'csk'):
        q = np.array(entry['q'])
        out.append(('insert', f'insert{size}x{int(entry.get("li", S["li"]))}',
                    tube_mesh(q, d, S['ri'], S['d'] / 2, entry.get('li', S['li'])), f'резьбовая вставка {size}'))
    elif t == 'nut':
        out.append(('nut', f'nut{size}', nut_mesh(np.array(entry['q']), d, size), f'гайка {size}'))
    elif t == 'tnut':
        out.append(('T-nut', f'tnut{size}_2020', tnut_mesh(np.array(entry['q']), d, entry['ax'], entry['side'], size), f'Т-гайка {size} для паза 6 профиля 2020'))
    if 'washer' in entry:                       # rev. 0.18e: a large washer under the head (over a profile's slot)
        w = np.array(entry['washer'])
        ro, th = {'M3': (4.5, 0.8), 'M4': (6.0, 1.0), 'M5': (7.5, 1.2)}[size]
        out.append(('washer', f'washer{size}_DIN9021', tube_mesh(w, -d, ro, S['d'] / 2 + 0.1, th), f'шайба {size} увеличенная (DIN 9021, Ø{2 * ro:.0f})'))
    return out


# ------------------------------------------------------------------ applying the plan
_PLATES = {}


def _plate_mesh(pl):
    if pl['name'] not in _PLATES:
        import geo
        _PLATES[pl['name']] = geo.from_arrays(np.array(pl['mesh'][0]), np.array(pl['mesh'][1]))
    return _PLATES[pl['name']]


def _lay(m, w):
    """a plate laid on the bed: its face w down"""
    w = np.asarray(w, float); w = w / np.linalg.norm(w)
    z = np.array([0.0, 0.0, -1.0])
    v = np.cross(w, z); s_ = np.linalg.norm(v); c = float(w @ z)
    if s_ < 1e-9:
        R = np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    else:
        k = v / s_; K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        R = np.eye(3) + s_ * K + (1 - c) * K @ K
    m2 = m.transform(np.hstack([R, np.zeros((3, 1))]).tolist())
    b = m2.bounding_box()
    m2 = m2.translate((-(b[0] + b[3]) / 2, -(b[1] + b[4]) / 2, -b[2]))
    # the same plate in the same pose on the bed wherever it sits in the case: long side along x, an angle's upright
    # leg toward -x (one shape to print, one number)
    b = m2.bounding_box()
    if b[4] - b[1] > b[3] - b[0] + 1e-6:
        m2 = m2.transform([[0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0]])
    V = _verts(m2)
    up = V[V[:, 2] > 3.5]
    if len(up) and up[:, 0].mean() > 0.0:
        m2 = m2.transform([[-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 1, 0]])
    return m2


_REST = {}        # host name -> its vertices, faces and key at rest (before the bosses): the poses of moving hosts in other states
_DONE = {}        # (host, id(mesh), pose key) -> the host's mesh with its bosses
_JOINED = {}      # a moving host's mesh at rest with its bosses
_PARTS = None     # [(fastener index, name, suffix, bom, mesh at rest, note)]


def _verts(m):
    return np.asarray(m.to_mesh().vert_properties)[:, :3].astype(float)


_ROUND = {}


def _round(name):
    if name not in _ROUND:
        import geo
        _ROUND[name] = geo.revolved(*_REST[name][:2])
    return _ROUND[name]


def _by_order(name, m):
    """the pose by the vertices in their order, None if they do not correspond"""
    import geo
    A = _REST[name][0]; B = _verts(m)
    if A.shape != B.shape:
        return None
    R, t = geo._kabsch(A, B)
    return (R, t) if np.abs(A @ R.T + t - B).max() <= 2e-3 else None


def _fit(name, m, hints):
    import geo, rcache as RC
    A, F, k = _REST[name]
    B, G = geo.to_arrays(m)
    B = np.asarray(B, float)
    r = RC.store('rigid_pose', [os.path.join(HERE, 'geo.py')], 'geo.rigid_pose by hints of the motion, v2').get(
        (k, RC.array_key(B)) + ((RC.array_key(np.round([np.c_[h] for h in hints], 6)),) if hints and _round(name) else ()),
        lambda: geo.rigid_pose(A, F, B, G, hints))
    return None if r is None else r[:2]


_SOFT = ('spring', 'cord', 'tail', 'tape')


def _turns(mov, parts, turns):
    """the distinct poses, in this state, of the parts of one motion whose shape tells their turn"""
    if mov not in turns:
        turns[mov] = out = []
        own = [p for p in parts if p.mov == mov and p.name in _REST and p.kind != 'ref' and not p.name.endswith(_SOFT)
               and not p.name.startswith(PREFIX) and not _round(p.name)]
        for p in own:
            _add_turn(out, _by_order(p.name, getattr(p, '_pre', p.mesh)))      # (before its bosses: they may be on already)
        if not out:
            for p in sorted(own, key=lambda p: len(_REST[p.name][0]))[:3]:
                _add_turn(out, _fit(p.name, getattr(p, '_pre', p.mesh), []))
    return turns[mov]


def _add_turn(out, Rt):
    if Rt is not None and len(out) < 16 and not any(np.abs(Rt[0] - h[0]).max() < 1e-6 and np.abs(Rt[1] - h[1]).max() < 1e-3 for h in out):
        out.append(Rt)


def _pose(name, q, parts, turns):
    """the rigid motion (R, t) of a part from rest to its state's mesh; None if it is not rigid. rev. 0.18g: a boolean
    sorts the vertices anew, and a part whose vertices came in another order silently lost its screws and bosses in
    that state; now geo.rigid_pose finds it, helped by the poses of the parts of the same motion (turns). A body of
    revolution takes its turn from them always: by its own vertices a shaft turned by one facet has not moved."""
    if name not in _REST:
        return None
    r = _by_order(name, q.mesh)
    if q.kind == 'ref' or q.name.endswith(_SOFT):
        return r
    if _round(name):
        hints = _turns(q.mov, parts, turns)
        return (_fit(name, q.mesh, hints) if hints else None) or r or _fit(name, q.mesh, [])
    if r is None:
        r = _fit(name, q.mesh, _turns(q.mov, parts, turns))
        if q.mov in turns:
            _add_turn(turns[q.mov], r)
    return r


def _moved(m, Rt):
    if Rt is None:
        return m
    R, t = Rt
    if np.abs(R - np.eye(3)).max() < 1e-9 and np.abs(t).max() < 1e-9:
        return m
    return m.transform(np.hstack([R, t[:, None]]).tolist())


def apply(parts, st=None):
    """the fasteners of data/fasteners.json as parts (kind 'buy'), and the bosses and lugs they need on their parts;
    on a moving part they move with it (its pose from rest). Their holes are cut by bores.py. Registers the overlaps
    of each fastener with its own parts in checks.EXTRA."""
    global _PARTS
    F = load()
    if not F:
        return parts
    import parts as PT
    import checks
    if any(p.name.startswith(PREFIX) for p in parts):
        return parts
    # the case's seam plates and angles (printed parts of their own)
    if F.get('plates') and any(p.group == 'case' for p in parts):
        import geo
        for pl in F['plates']:
            m = _plate_mesh(pl)
            w = np.array(pl['w'])
            parts = parts + [PT.Part(pl['name'], 'case', 'print', m, (70, 80, 110), 'case_seam_' + pl['kind'], 'PETG',
                                     note=('накладка шва' if pl['kind'] == 'strip' else 'уголок шва') + f' корпуса: {pl["a"]} — {pl["b"]}, по винту М3 '
                                          'изнутри во вставку М3×3 каждой панели (ред. 0.16b, fasteners.py)',
                                     printable=PT.with_rebuild((lambda m=m, w=w: _lay(m, w)), (lambda mm, w=w: _lay(mm, w))))]
    by = {p.name: p for p in parts}
    rest = st is None or st == PT.State(case=st.case)
    if rest:
        for p in parts:
            if p.mov != 'fixed' and p.name not in _REST:
                import geo, rcache
                V_, F_ = geo.to_arrays(p.mesh)
                _REST[p.name] = (np.asarray(V_, float), F_, rcache.array_key(np.asarray(V_, float)))
    elif not _REST:
        PT.build(PT.State())
    if _PARTS is None:
        _PARTS = []
        for i, e in enumerate(F['fasteners']):
            made = parts_of(e, i)
            seen = {}
            for suffix, *_ in made:
                seen[suffix] = seen.get(suffix, 0) + 1
            cnt, names = {}, []
            for suffix, bom, mesh, note in made:
                cnt[suffix] = cnt.get(suffix, 0) + 1
                nm = f'{suffix} {e["size"]} {i + 1:04d}' + (f'/{cnt[suffix]}' if seen[suffix] > 1 else '')
                names.append(nm)
                HOST[nm] = e['a']               # rev. 0.16d: the part on the head's side (the page moves it with that part)
                _PARTS.append((i, nm, suffix, bom, mesh, note))
            near = {e['a'], e['b']} | set(e.get('through', []))      # rev. 0.16c: parts the screw only passes through
            near |= {p.name for p in parts if p.kind == 'inlay' and p.name.startswith((e['a'] + ' ', e['b'] + ' '))}
            for r_ in (e['a'], e['b']):
                if r_.startswith('rail MGN12 '):        # the carriages run over the heads sunk in the rail
                    near |= {p.name for p in parts if p.name.startswith('MGN12H block ' + r_.split()[2] + ' ')}
                if r_.startswith('tape rail MGN7'):
                    near |= {'tape slider MGN7C'}
            for nm in names:
                checks.EXTRA[nm] = near | set(names) - {nm}
    # the poses of the hosts in this state
    poses, turns = {}, {}

    def pose_of(n):
        if n not in poses:
            q = by.get(n)
            poses[n] = None if q is None else ((np.eye(3), np.zeros(3)) if q.mov == 'fixed' or rest else _pose(n, q, parts, turns))
        return poses[n]
    # the bosses and lugs
    ears = {}
    for e in F['fasteners']:
        for sp in e.get('ears', []):
            ears.setdefault(sp[0], []).append(sp[1:])
    for n, sps in ears.items():
        q = by.get(n)
        if q is None:
            continue
        Rt = pose_of(n)
        if Rt is None and q.mov != 'fixed':
            continue
        key = n                                  # only fixed parts are kept: the same in every state
        if not hasattr(q, '_pre'):
            q._pre = q.mesh
        if q.mov == 'fixed' and key in _DONE:
            q.mesh = _DONE[key]
        else:
            m = q.mesh
            if q.mov == 'fixed' or rest or key not in _JOINED:
                for sp in sps:
                    m = (m - _moved(ear_mesh(sp), Rt)) if sp[0] == 'cut' else (m + _moved(ear_mesh(sp), Rt))
            if q.mov == 'fixed':                 # the same mesh in every state (the builders' memo): kept
                _DONE[key] = m
            # rev. 0.18f: a moving part keeps the vertices it has at rest: the boss joined in another pose, its face in the
            # part's face but for the rounding, could come out split otherwise, and the part was taken for one that changes
            # its shape (reading cord frame)
            elif rest:
                _JOINED[key] = m
            elif key in _JOINED:
                m = _moved(_JOINED[key], Rt)
            q.mesh = m
        pr = q.printable
        if pr is not None and hasattr(pr, 'rebuild') and not getattr(q, '_ears', False):
            q._ears = True
            q.printable = PT.with_rebuild(lambda pr=pr, m=q.mesh: pr.rebuild(m), pr.rebuild)
    out = list(parts)
    for i, nm, suffix, bom, mesh, note in _PARTS:
        e = F['fasteners'][i]
        host = by.get(e['b']) or by.get(e['a'])
        if host is None:
            continue
        hn = host.name
        Rt = pose_of(hn)
        if Rt is None and host.mov != 'fixed':
            hn = e['a'] if hn == e['b'] else e['b']
            Rt = pose_of(hn)
            if Rt is None:
                continue
        col = (181, 152, 82) if suffix == 'insert' else (150, 150, 160) if suffix == 'bracket' else PT.COL['steel']
        mat = 'латунь' if suffix == 'insert' else 'алюминий' if suffix == 'bracket' else 'сталь'
        rc_ = recess_of(e, nm)
        shown = mesh if rc_ is None else mesh - rc_
        out.append(PT.Part(nm, host.group, 'buy', _moved(shown, Rt), col, bom, mat,
                           note=f'{note}: {e["a"]} — {e["b"]} (ред. 0.16b, fasteners.py)', mov=host.mov,
                           cut=_moved(pocket_mesh(e), Rt) if suffix == 'insert' else None if rc_ is None else _moved(mesh, Rt)))
    return out


PREFIX = ('screw M', 'screw 2', 'insert M', 'nut M', 'T-nut M', 'bracket M', 'grub M', 'washer M', 'case seam plate')


# ------------------------------------------------------------------ the plan
def _tnut_entry(tile, prof, x, y):
    """the countersunk M5 from under a tile of the base into a T-nut in the profile's bottom slot (as try_tnut makes it)"""
    import supports as SUP
    ax = SUP.profile_boxes()[prof][1]
    av = [1.0, 0.0, 0.0] if ax == 0 else [0.0, 1.0, 0.0]
    sv = [0.0, 1.0, 0.0] if ax == 0 else [1.0, 0.0, 0.0]
    z0, z1 = SUP.PLATE_Z
    return dict(type='tnut', size='M5', p=[x, y, z0], d=[0.0, 0.0, 1.0], L=8, q=[x, y, z1], ax=av, side=sv,
                tA=round(z1 - z0, 2), csk=True, ears=[], a=tile, b=prof)


def base_sync(res, names=None):
    """rev. 0.18e: the base's screws, point by point (until 0.18d the feet's screws went into the plan all at once and
    only into a plan that had none yet: the points feet.py added later -- 12 of 0.17/0.18 -- had holes and no screws):
    * the single plate of old plans ('base plate') -> the tile under the screw;
    * the M5 from the tiles into the profiles: as supports.profile_m5 has them (kept in their places where they stay);
    * the feet: an entry for each point of data/feet.json that has none, entries of points it no longer has dropped.
    names: the parts of the model (a part not in it keeps no screws). The list keeps its order where it can (the
    fasteners' names carry their place in it). -> (added, dropped)"""
    import supports as SUP
    import feet as FEET
    z0 = SUP.PLATE_Z[0]
    tile_at = lambda p: SUP.tile_name(SUP.tile_of(p[0], p[1]))
    for e in res:
        for k_ in ('a', 'b'):
            if e[k_] == 'base plate':
                e[k_] = tile_at(e['p'])
        if 'through' in e:
            e['through'] = [tile_at(e['p']) if t == 'base plate' else t for t in e['through']]
    added = dropped = 0
    # the profiles' M5
    want = [[SUP.tile_name(k), pr, x, y] for k, pr, x, y in SUP.profile_m5()]
    key = lambda w: (w[1], round(w[2], 1), round(w[3], 1))
    left = {key(w): w for w in want}
    out = []
    spare = []
    for e in res:
        if e['type'] == 'tnut' and SUP.is_base(e['a']) and e['b'] in SUP.FRAME_PROFILES:
            k_ = (e['b'], round(e['p'][0], 1), round(e['p'][1], 1))
            if k_ in left:
                w = left.pop(k_)
                out.append(_tnut_entry(*w))
            else:
                out.append(None); spare.append((len(out) - 1, e['b']))
            continue
        out.append(e)
    for pos, prof in spare:                         # a place given up: the profile's new one takes its place in the list
        w = next((w for k_, w in left.items() if w[1] == prof), None)
        if w is not None:
            del left[key(w)]
            out[pos] = _tnut_entry(*w)
        else:
            dropped += 1
    for w in left.values():
        out.append(_tnut_entry(*w)); added += 1
    res[:] = [e for e in out if e is not None]
    # the feet
    F = FEET.load().get('parts', {})
    pts = {}
    for name, ps_ in F.items():
        if names is not None and name not in names:
            continue
        for q in ps_:
            pts[(name, round(q['x'], 2), round(q['y'], 2))] = q
    have = set()
    keep = []
    for e in res:
        if e['type'] in ('csk', 'self') and SUP.is_base(e['a']):
            k_ = (e['b'], round(e['p'][0], 2), round(e['p'][1], 2))
            if k_ not in pts or k_ in have:
                dropped += 1
                continue
            have.add(k_)
            e['a'] = tile_at(e['p'])
        keep.append(e)
    res[:] = keep
    for (name, x, y), q in pts.items():
        if (name, x, y) in have:
            continue
        added += 1
        if q['kind'] == 'self':
            res.append(dict(type='self', size='2.2', p=[q['x'], q['y'], z0], d=[0.0, 0.0, 1.0], L=8, a=tile_at((x, y)), b=name))
        else:
            res.append(dict(type='csk', size='M2' if q['kind'] == 'inner2' else 'M3', p=[q['x'], q['y'], z0], d=[0.0, 0.0, 1.0], L=8,
                            q=[q['x'], q['y'], 0.0], li=4.0, a=tile_at((x, y)), b=name))
    return added, dropped


def base_check(res=None):
    """rev. 0.18e: every hole of the base has its screw and every screw of the base its hole -> [problems]"""
    import supports as SUP
    import feet as FEET
    res = load().get('fasteners', []) if res is None else res
    bad = []
    F = FEET.load().get('parts', {})
    want = {(n, round(q['x'], 2), round(q['y'], 2)) for n, ps_ in F.items() for q in ps_}
    have = [(e['b'], round(e['p'][0], 2), round(e['p'][1], 2)) for e in res if e['type'] in ('csk', 'self') and SUP.is_base(e['a'])]
    bad += [f'нет винта: {n} ({x}, {y})' for n, x, y in sorted(want - set(have))]
    bad += [f'винт без отверстия: {n} ({x}, {y})' for n, x, y in sorted(set(have) - want)]
    bad += [f'винт дважды: {k}' for k in sorted({k for k in have if have.count(k) > 1})]
    m5 = {(SUP.tile_name(k), pr, round(x, 1), round(y, 1)) for k, pr, x, y in SUP.profile_m5()}
    got = [(e['a'], e['b'], round(e['p'][0], 1), round(e['p'][1], 1)) for e in res
           if e['type'] == 'tnut' and SUP.is_base(e['a']) and e['b'] in SUP.FRAME_PROFILES]
    bad += [f'нет М5 к профилю: {t} — {pr} ({x}, {y})' for t, pr, x, y in sorted(m5 - set(got))]
    bad += [f'лишний М5 к профилю: {t} — {pr} ({x}, {y})' for t, pr, x, y in sorted(set(got) - m5)]
    for e in res:
        if any(n == 'base plate' for n in [e['a'], e['b']] + e.get('through', [])):
            bad.append(f'старое имя основания: {e["a"]} — {e["b"]}')
        for n in [e['a'], e['b']] + e.get('through', []):
            if SUP.is_base(n) and n != 'base plate' and SUP.tile_name(SUP.tile_of(e['p'][0], e['p'][1])) != n:
                bad.append(f'винт не в своей части основания: {e["a"]} — {e["b"]} {e["p"][:2]}')
    return bad


def plan():
    FORCED = set()                                  # rev. 0.16d: joints planned again because their fastener was dropped
    os.environ['TPM_NO_FASTENERS'] = '1'
    sys.path.insert(0, HERE)
    import trimesh
    import parts as PT
    import params as P
    import supports as SUP
    import geo
    from geo import box, cyl
    st = PT.State()
    ps = PT.build(st)
    by = {p.name: p for p in ps}
    bbs = {p.name: np.array(p.mesh.bounding_box()) for p in ps}
    joints = json.load(open(JOINTS, encoding='utf-8'))['joints']
    rot = PT.drive_axes()
    TM = {}

    def tm(n):
        if n not in TM:
            V, Fc = geo.to_arrays(by[n].mesh)
            TM[n] = trimesh.Trimesh(V, Fc, process=False)
        return TM[n]

    # rev. 0.16b: where the moving parts go -- their poses over the states of the quick check (the cycle at several
    # rows and columns, idle cycles, the shuttle's slides, the carriage, keys), all the keys pressed at once and all the
    # frames down; a fastener (its head, nut, boss) keeps 0.5 mm off every pose of every part that moves against it
    sys.path.insert(0, os.path.join(ROOT, 'tools', 'physics'))
    import quickcheck as QC, scenarios as SC
    sts = [s_ for _, s_ in QC.states(fast=True)]
    # rev. 0.16b: and the states of scenarios.py where things go farthest: every letter of the shuttle at the line, the
    # print unit's slides, the carriage over the whole line with the hammer, the escapement's states
    for pos in np.arange(0, 10.01, 1.0):
        for row in (P.REST_ROW, 0, 7):
            sts.append(PT.State(pos=float(pos), row=row))
    for su in (9, 17):
        for pos in (0, 10):
            sts.append(PT.State(pos=pos, slide_u=su, row=7, hammer=1.0))
    for car in np.linspace(P.CAR_X_START, P.CAR_X_END, 33):
        sts.append(PT.State(car=float(car), hammer=1.0, slide_u=0))
    sts += [s_ for s_, _ in SC.escape_states()]
    allfr, pressed = {}, {}
    for k in PT.key_list():
        for f_, v_ in SC.key_frames(k, 0).items():
            allfr[f_] = max(allfr.get(f_, 0.0), v_)
        pressed[k['n']] = 1.0
    sts.append(PT.State(pressed=pressed, frames=allfr, lock=1.0))
    SWEEP = {}
    cache = os.path.join(ROOT, 'gen', 'model', 'sweep_cache.pkl')
    import pickle, hashlib
    sig = hashlib.md5((json.dumps(sorted((q.name, [round(float(x), 2) for x in bbs[q.name]]) for q in ps)) + str(len(sts)) + 'ref').encode()).hexdigest()
    got = None
    if os.path.exists(cache):
        try:
            got = pickle.load(open(cache, 'rb'))
        except Exception:
            got = None
    if got and got.get('sig') == sig:
        for n_, L_ in got['sweep'].items():
            SWEEP[n_] = [(np.array(bb), geo.from_arrays(V, F_)) for bb, V, F_ in L_]
    else:
        for st_ in sts:
            for q in PT.build(st_):
                if q.mov == 'fixed' or q.name not in by:      # the paper and the ribbon too
                    continue
                bb = np.array(q.mesh.bounding_box())
                L_ = SWEEP.setdefault(q.name, [])
                if not any(np.abs(bb - x[0]).max() < 0.6 for x in L_):
                    L_.append((bb, q.mesh))
        os.makedirs(os.path.dirname(cache), exist_ok=True)
        pickle.dump(dict(sig=sig, sweep={n_: [(bb.tolist(),) + geo.to_arrays(m_) for bb, m_ in L_] for n_, L_ in SWEEP.items()}),
                    open(cache, 'wb'))
    print(f'  poses: {sum(len(v) for v in SWEEP.values())} of {len(SWEEP)} moving parts over {len(sts)} states', flush=True)
    G = 0.8
    PT._MEMO.clear()
    import gc; gc.collect()

    EARS = {}                     # bosses added to parts so far: part -> [column meshes]
    taken = []                    # fasteners set so far: their meshes (room for heads, nuts)

    def free(m, mov, skip):
        """no other part in m at rest, nor any pose of a part of another motion within 0.5 mm"""
        b = np.array(m.bounding_box())
        grown = None
        for q in ps:
            if q.name in skip:
                continue
            if q.mov != 'fixed' and q.mov != mov and q.name in SWEEP:
                for qb, qm in SWEEP[q.name]:
                    if (qb[:3] - G < b[3:]).all() and (qb[3:] + G > b[:3]).all():
                        if grown is None:
                            grown = geo.Manifold.batch_hull([m.translate((sx * G, sy * G, sz * G)) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
                        if (qm ^ grown).volume() > 1e-3:
                            BLK.append('~' + q.name); return False
                continue
            qb = bbs[q.name]
            if (qb[:3] < b[3:]).all() and (qb[3:] > b[:3]).all():
                if (q.mesh ^ m).volume() > 1e-3:
                    BLK.append(q.name); return False
        for t in taken:
            if (t ^ m).volume() > 1e-3:
                BLK.append('fastener'); return False
        for n_, ms_ in EARS.items():
            if n_ in skip:
                continue
            for e_ in ms_:
                if (e_ ^ m).volume() > 1e-3:
                    return False
        return True

    def free_rest(m, skip):
        """rev. 0.16d: no other part in m at rest (nor a fastener or a boss placed): what the order of assembly sees
        when a part goes in along its way"""
        b = np.array(m.bounding_box())
        for q in ps:
            if q.name in skip:
                continue
            qb = bbs[q.name]
            if (qb[:3] < b[3:]).all() and (qb[3:] > b[:3]).all() and (q.mesh ^ m).volume() > 1e-3:
                BLK.append(q.name); return False
        for t in taken:
            if (t ^ m).volume() > 1e-3:
                BLK.append('fastener'); return False
        return all((e_ ^ m).volume() <= 1e-3 for n_, ms_ in EARS.items() if n_ not in skip for e_ in ms_)

    def nut_way_free(q, d, size, L, skip):
        """rev. 0.16d: a nut goes onto its screw along the screw's axis from beyond its seat (as tools/assembly/plan.py
        puts it in: L + 2 mm): that way must be free at rest, or the nut cannot be put on (a nut of 0.16c under the
        eye of rod Y)"""
        S = SIZE[size]
        q = np.asarray(q, float); d = np.asarray(d, float)
        way = cyl(tuple(q + (S['m'] + 0.05) * d), tuple(q + (S['m'] + L + 2.0) * d), S['s'] / math.sqrt(3), 24)
        return free_rest(way, skip)

    def grub_way_free(outer, u, size, L, holder, rod):
        """rev. 0.16d: a set screw goes in along its axis from beyond the hub's face (tools/assembly/plan.py: L + 2 mm):
        from where its hole leaves the holder (the farthest exit over the hole's section: a cam's face is curved) on,
        nothing may stand, the holder neither (the pulley's rim over its hub: the key's way of 6 mm did not reach it)"""
        S = SIZE[size]
        outer = np.asarray(outer, float); u = np.asarray(u, float)
        _, e1, e2 = _frame(u)
        r = S['d'] / 2
        far = 0.0
        for k in range(12):
            a_ = 2 * math.pi * k / 12
            for rr in (0.0, 0.95 * r):
                o = outer - 1.0 * u + rr * (math.cos(a_) * e1 + math.sin(a_) * e2)
                far = max(far, ray_len(holder, o, u) - 1.0)
        s_ = outer + (max(far, 0.0) + 0.3) * u
        # the holder's face more than 3 mm past the hole's axis point (a cam's curved face is under 2): material of the
        # holder grown over the hole (the pulley's wheel at its hub) -- no way in
        ok_ = far <= 3.0 and free_rest(cyl(tuple(s_), tuple(s_ + (L + 2.0) * u), r + 0.1, 16), {rod})
        if os.environ.get('TPM_FAST_DEBUG'):
            print('      grub way: far', round(far, 2), 'from', np.round(s_, 2).tolist(), 'free', ok_, BLK[-1:] if not ok_ else '', flush=True)
        return ok_

    def _fkey(e):
        return (e['type'], e['a'], e['b'], tuple(round(float(x), 2) for x in e['p']))

    def assembly_refused():
        """rev. 0.16d: the fasteners the order of assembly could not put in along their way (gen/assembly/verify.json,
        numbered as data/fasteners.json was when it ran): their keys (type, parts, head's point)"""
        try:
            V = json.load(open(os.path.join(HERE, '..', '..', 'gen', 'assembly', 'verify.json'), encoding='utf-8'))
            F0 = json.load(open(DATA, encoding='utf-8'))['fasteners']
        except (OSError, ValueError, KeyError):
            return set()
        out_ = set()
        for f_ in V.get('bad', []):
            nm_ = (f_.get('part') if isinstance(f_, dict) else str(f_)).split(':')[0]
            if nm_.split()[0] in ('nut', 'grub') and len(nm_.split()) > 2:
                i_ = int(nm_.split()[2].split('/')[0]) - 1
                if 0 <= i_ < len(F0):
                    out_.add(_fkey(F0[i_]))
        return out_

    def inlays(n):
        return {q.name for q in ps if q.kind == 'inlay' and q.name.startswith(n + ' ')}

    HOSTPOSE = {}

    def host_poses(n):
        """the rigid motions of a moving part from rest to its poses in the sweep"""
        if n not in HOSTPOSE:
            out_ = []
            A_ = _verts(by[n].mesh)
            for _, qm in SWEEP.get(n, []):
                B_ = _verts(qm)
                if len(B_) != len(A_):
                    continue
                ca, cb = A_.mean(0), B_.mean(0)
                U_, _, Vt = np.linalg.svd((A_ - ca).T @ (B_ - cb))
                dd = np.sign(np.linalg.det(Vt.T @ U_.T))
                R = Vt.T @ np.diag([1.0, 1.0, dd]) @ U_.T
                t = cb - R @ ca
                if np.abs(A_ @ R.T + t - B_).max() < 0.05 and (np.abs(R - np.eye(3)).max() > 1e-6 or np.abs(t).max() > 1e-3):
                    out_.append((R, t))
            HOSTPOSE[n] = out_
        return HOSTPOSE[n]

    def carried_free(m, host, skip):
        """a fastener on a moving part, carried with it through its poses, clear of the fixed parts"""
        for Rt in host_poses(host):
            mm = _moved(m, Rt)
            bm = np.array(mm.bounding_box())
            for q in ps:
                if q.mov != 'fixed' or q.name in skip:
                    continue
                qb = bbs[q.name]
                if (qb[:3] < bm[3:]).all() and (qb[3:] > bm[:3]).all() and (q.mesh ^ mm).volume() > 1e-3:
                    BLK.append('%' + q.name)
                    return False
        return True

    def reach_free(m, mov, skip):
        """no pose of a part of another motion within G of m"""
        b = np.array(m.bounding_box())
        grown = None
        for nq, L_ in SWEEP.items():
            if nq in skip or by[nq].mov == mov:
                continue
            for qb, qm in L_:
                if (qb[:3] - G < b[3:]).all() and (qb[3:] + G > b[:3]).all():
                    if grown is None:
                        grown = geo.Manifold.batch_hull([m.translate((sx * G, sy * G, sz * G)) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
                    if (qm ^ grown).volume() > 1e-3:
                        return False
        return True

    def growable(n):
        """a part that can take a boss: printed, not a panel of the case (their faces are the ornament)"""
        return by[n].kind == 'print' and (by[n].group != 'case' or n.startswith('case standoff'))

    def column(part, p0, p1, r, other):
        """material of part round the column p0-p1 of radius r: (ok, ear mesh or None) -- the part as it is, or a boss
        added to it where it is free"""
        c = cyl(tuple(p0), tuple(p1), r, 24)
        v = c.volume()
        have = (by[part].mesh ^ c).volume()
        if have >= 0.97 * v:
            return True, None
        if not growable(part):
            return False, None
        ear = c - by[part].mesh
        if not free(ear, by[part].mov, {part}):
            return False, None
        if by[part].mov != 'fixed' and part != 'font ring':     # (the ring's lugs stay under the feet of its blocks)
            # a boss on a moving part goes where the check of rest does not look (a cam's hub under its follower):
            # only inside the hull of the part and its partner, which the moving neighbours already keep clear of
            hull = (by[part].mesh + by[other].mesh).hull() if other in by else by[part].mesh.hull()
            if (ear - hull).volume() > max(0.05, 0.1 * ear.volume()):
                return False, None
        return True, ['col', list(map(float, p0)), list(map(float, p1)), float(r)]

    def inside(part, m, tol=0.03):
        v = m.volume()
        return v > 0 and (by[part].mesh ^ m).volume() >= (1 - tol) * v

    def ray_len(n, o, d):
        """how far from o along d one leaves part n: o just inside, or in a gap of up to 0.6 mm before it"""
        loc, _, _ = tm(n).ray.intersects_location([o], [d])
        if not len(loc):
            return 0.0
        ds = np.sort(((loc - o) @ d))
        ds = ds[ds > 1e-6]
        if not len(ds):
            return 0.0
        if len(ds) % 2 == 0 and ds[0] < 0.6 and len(ds) >= 2:      # o outside: through the gap and the part
            return float(ds[1])
        return float(ds[0])

    PATCH = {}

    def patch(a, b, n_samples=4000, tol=0.2):
        k_ = (a, b, round(tol, 3), id(by[a].mesh))
        if k_ not in PATCH:
            PATCH[k_] = patch0(a, b, n_samples, tol)
        return PATCH[k_]

    def patch0(a, b, n_samples=4000, tol=0.2):
        """points of a's surface within tol of b, with a's outward normals (sampled on a's faces near b only)"""
        A = tm(a)
        bb = bbs[b]
        tri = A.triangles
        lo_ = tri.min(1); hi_ = tri.max(1)
        near = ((hi_ > bb[:3] - 1.0) & (lo_ < bb[3:] + 1.0)).all(1)
        if not near.any():
            return None, None
        sub = A.submesh([np.nonzero(near)[0]], append=True)
        pts, fi = trimesh.sample.sample_surface(sub, n_samples, seed=1)
        keep = ((pts > bb[:3] - 0.3) & (pts < bb[3:] + 0.3)).all(1)
        pts, fi = pts[keep], fi[keep]
        if not len(pts):
            return None, None
        B = tm(b)
        dist = np.concatenate([trimesh.proximity.closest_point(B, pts[i:i + 300])[1] for i in range(0, len(pts), 300)])
        k = dist < tol
        return pts[k], sub.face_normals[fi[k]]

    def is_metal(n):
        return by[n].mat.startswith(METAL) or by[n].kind == 'cut' and not by[n].mat.startswith('фанера')

    def is_profile(n):
        return (by[n].bom or '').startswith('2020x')

    def try_screw(a, b, p, d, size, kinds):
        f = try_screw0(a, b, p, d, size, kinds)
        if f is not None and not sane(f, a, b):
            WHY.append('third'); return None
        if f is not None and not access(f, a, b):
            WHY.append('access'); return None
        return f

    def rest_free(m, skip):
        bm = np.array(m.bounding_box())
        for q in ps:
            if q.name in skip:
                continue
            qb = bbs[q.name]
            if (qb[:3] < bm[3:]).all() and (qb[3:] > bm[:3]).all() and (q.mesh ^ m).volume() > 1e-3:
                BLK.append('@' + q.name); return False
        for t in taken:
            tb = t.bounding_box()
            if tb[0] < bm[3] and tb[3] > bm[0] and tb[1] < bm[4] and tb[4] > bm[1] and tb[2] < bm[5] and tb[5] > bm[2]:
                if (t ^ m).volume() > 1e-3:
                    BLK.append('@fastener'); return False
        return True

    def access(f, a, b):
        """the screw goes in along its axis: its length's worth of room over its head (the machine at rest, the
        other fasteners in)"""
        S = SIZE[f['size']] if f['size'] in SIZE else SIZE['M3']
        d = np.array(f['d']); h = np.array(f['p'])
        top = h if (f.get('csk') or f['type'] in ('csk', 'self')) else h - S['k'] * d
        m = cyl(tuple(top - 0.05 * d), tuple(top - (f['L'] + 2.0) * d), S['dk'] / 2 + 0.3, 24)
        return rest_free(m, {a, b})

    def try_screw0(a, b, p, d, size, kinds):
        """a screw with its head on a's side bearing at a's outer face, into b at the contact point p along d (a -> b).
        Where a part has too little material round the hole, a printed part gets a boss (an ear) round it."""
        S = SIZE[size]
        tA = 0.05 + ray_len(a, p - 0.05 * d, -d)
        if tA <= 0.3 or tA > 25.0:
            WHY.append('thinA'); return None
        tA = max(tA, 1.2)                                # a boss at least 1.2 under the head
        h = p - tA * d                                   # the head's seat
        ok, earA = column(a, h, p - 0.02 * d, S['rc'] + WALL_A, b)
        if not ok:
            WHY.append('wallA'); return None
        head_room = cyl(tuple(h - (S['k'] + 1.0) * d), tuple(h - 0.02 * d), S['dk'] / 2 + 0.3, 24)
        csk = False
        if not free(head_room, by[a].mov, {a}):
            # a countersunk head, flush with a's face, needs no room over it
            if tA < S['dk'] / 2 - S['d'] / 2 + 0.3 or not free(cyl(tuple(h - 0.3 * d), tuple(h - 0.02 * d), S['dk'] / 2 + 0.2, 24), by[a].mov, {a}):
                WHY.append('head'); return None
            csk = True
        tB = 0.05 + ray_len(b, p + 0.05 * d, d)
        ears = [[a, earA]] if earA is not None else []
        if by[b].group == 'case' and not b.startswith(('case standoff', 'case seam plate', 'case lip')):
            kinds = ['insert', 'pt']                     # nothing on the ornament: blind, an insert or a screw for plastics
        for kind in kinds:
            if kind == 'insert' and not is_metal(b):
                li = S['li']
                if by[b].group == 'case' and not b.startswith('case standoff') and size == 'M3' and \
                        not inside(b, cyl(tuple(p + 0.02 * d), tuple(p + (li + 0.8) * d), S['ri'] + WALL_B, 24)):
                    li = 3.0                             # a short insert M3x3 in a 4 mm panel: 1 mm of skin on the face
                ok, earB = column(b, p + 0.02 * d, p + (li + (0.6 if li < S['li'] else 0.8)) * d, S['ri'] + WALL_B, a)
                if ok:
                    L = std_len(tA + li - 0.5)
                    if L - tA > li + 0.3:
                        L = max(x for x in LENGTHS if x - tA <= li + 0.3)
                    if L - tA >= 0.6 * li:
                        e2 = ears + ([[b, earB]] if earB is not None else [])
                        return dict(type='insert', size=size, p=h.tolist(), d=d.tolist(), L=L, q=p.tolist(), li=li,
                                    tA=round(tA, 2), tB=round(tB, 2), ears=e2, csk=csk)
                WHY.append('insB')
            if kind == 'tap' and (by[b].bom or '').startswith('MGN') and tA > 3.0:
                # a carriage of a linear guide: its tapped holes are 4 mm deep (M3), the head sinks 2 mm into the plate
                h2 = h + 2.0 * d
                L = std_len(tA - 2.0 + 4.0)
                if L - (tA - 2.0) <= 4.05:
                    return dict(type='tap', size=size, p=h2.tolist(), d=d.tolist(), L=L, tA=round(tA - 2.0, 2), tB=round(tB, 2), ears=ears, csk=False)
            if kind == 'tap' and is_metal(b) and tB >= 1.5 * S['d']:
                if inside(b, cyl(tuple(p + 0.05 * d), tuple(p + 1.5 * S['d'] * d), S['d'] / 2 + 0.8, 16)):
                    L = std_len(tA + 1.5 * S['d'])
                    if L - tA <= tB - 0.3:
                        return dict(type='tap', size=size, p=h.tolist(), d=d.tolist(), L=L, tA=round(tA, 2), tB=round(tB, 2), ears=ears, csk=csk)
                WHY.append('tapB')
            if kind == 'pt' and not is_metal(b):
                # a thread-forming screw for plastics straight into the printed part (a pilot of 0.8 d); into a panel of
                # the case as deep as 0.6 mm under its face (a deck is 3 mm: 2.4 of thread)
                deep = 2.2 * S['d']
                panel = by[b].group == 'case' and not b.startswith(('case standoff', 'case seam plate'))
                if panel:
                    deep = min(deep, tB - 0.6)
                ok, earB = column(b, p + 0.02 * d, p + (deep + (0.0 if panel else 0.6)) * d, S['d'] / 2 + (0.7 if size == 'M2' else 1.0), a)
                if ok and deep >= (2.2 if panel else 1.5 * S['d']):
                    L = std_len(tA + min(2.0 * S['d'], deep - 0.1))
                    if L - tA > deep + 0.3:
                        L = max([x for x in LENGTHS if x - tA <= deep + 0.05] or [0])
                    if L - tA >= min(1.5 * S['d'], deep - 0.4):
                        e2 = ears + ([[b, earB]] if earB is not None else [])
                        return dict(type='pt', size=size, p=h.tolist(), d=d.tolist(), L=L, tA=round(tA, 2), ears=e2, csk=csk)
                WHY.append('ptB')
            if kind == 'nut' and 0.3 < tB <= 16.0 and tA <= 16.0:
                ok, earB = column(b, p + 0.02 * d, p + (tB - 0.02) * d, S['rc'] + WALL_A * 0.75, a)
                if not ok:
                    WHY.append('nutB'); continue
                q = p + tB * d
                room = cyl(tuple(q + 0.02 * d), tuple(q + (S['m'] + 2.0) * d), S['s'] / math.sqrt(3) + 0.3, 24)
                if not free(room, by[b].mov, {b}):
                    WHY.append('nutroom'); continue
                L = std_len(tA + tB + S['m'] + 0.8)
                if not nut_way_free(q, d, size, L, {a, b}):
                    WHY.append('nutway'); continue
                e2 = ears + ([[b, earB]] if earB is not None else [])
                return dict(type='nut', size=size, p=h.tolist(), d=d.tolist(), L=L, q=q.tolist(), tA=round(tA, 2), tB=round(tB, 2), ears=e2, csk=csk)
        return None

    def sane(f, a, b):
        """the fastener's own parts go into nothing but its two parts (a pin, a neighbour behind the wall); on a
        moving part, carried through its poses, into no fixed part"""
        mv = by[b].mov if b in by else 'fixed'
        for _, _, m, _ in parts_of(f, 0):
            if not free(m, mv, {a, b}):
                return False
            if mv != 'fixed' and not carried_free(m, b, {a, b}):
                return False
        return True

    def try_tnut(a, prof, p, d, size='M5', csk=False, seat=None):
        """a screw through a into a T-nut in prof's slot; p on a's face against the profile, d into the profile;
        csk: countersunk, flush with a's outer face (the base plate); seat: the head's seat given (a rail's counterbore)"""
        ax, c, lo, hi = PT.slot_section(by[prof].mesh)
        k = int(np.argmax(np.abs(d)))
        if k == ax:
            WHY.append('t-axis'); return None
        j = 3 - ax - k
        q = np.array(p, float)
        q[j] = c[j]                                     # onto the slot's centre line
        sgn = np.sign(d[k])
        q[k] = c[k] - sgn * 10.0                         # on the profile's face
        if not (lo[ax] + 8 <= q[ax] <= hi[ax] - 8):
            WHY.append('t-end'); return None
        S = SIZE[size]
        if seat is not None:
            tA = float(seat)
        else:
            tA = 0.05 + ray_len(a, q - 0.05 * d, -d)
        if tA <= 0.3:
            return None
        h = q - tA * d
        earA = None
        if seat is None:
            ok, earA = column(a, h, q - 0.02 * d, S['rc'] + WALL_A, prof)
            if not ok:
                WHY.append('t-wallA'); return None
            if not csk and not free(cyl(tuple(h - (S['k'] + 1.0) * d), tuple(h - 0.02 * d), S['dk'] / 2 + 0.3, 24), by[a].mov, {a}):
                if tA < S['dk'] / 2 - S['d'] / 2 + 0.3 or not free(cyl(tuple(h - 0.3 * d), tuple(h - 0.02 * d), S['dk'] / 2 + 0.2, 24), by[a].mov, {a}):
                    WHY.append('t-head'); return None
                csk = True
        av = np.zeros(3); av[ax] = 1.0
        sv = np.zeros(3); sv[j] = 1.0
        nut = tnut_mesh(q, d, av, sv, size)
        for t in taken:
            if (t ^ nut).volume() > 1e-3:
                WHY.append('t-nut'); return None
        L = std_len(tA + TNUT['d0'] + 3.0)
        if L - tA > TNUT['d1'] + 1.5:
            L = max(x for x in LENGTHS if x - tA <= TNUT['d1'] + 1.5)
            if L - tA < TNUT['d0'] + 1.5:
                return None
        return dict(type='tnut', size=size, p=h.tolist(), d=d.tolist(), L=L, q=q.tolist(), ax=av.tolist(), side=sv.tolist(),
                    tA=round(tA, 2), csk=csk, ears=[[a, earA]] if earA is not None else [])

    def corner(A, B, n):
        """an angle bracket between profile A, whose end abuts profile B (n: from A into B, along A's axis), on a face
        of A whose normal runs along B's axis, so that both legs lie on a slot's centre line"""
        axA, cA, loA, hiA = PT.slot_section(by[A].mesh)
        axB, cB, loB, hiB = PT.slot_section(by[B].mesh)
        k = int(np.argmax(np.abs(n)))
        if axB == k:
            return None
        j = 3 - k - axB
        if abs(cA[j] - cB[j]) > 1.0:
            if os.environ.get('TPM_FAST_DEBUG'):
                print('    corner: slots off', A, B, round(float(cA[j] - cB[j]), 2))
            return None
        plane = hiA[k] if n[k] > 0 else loA[k]
        for sg in (1, -1):
            m = np.zeros(3); m[axB] = sg
            face = hiA[axB] if sg > 0 else loA[axB]
            # B must reach 21 mm beyond A's face along m
            if (sg > 0 and hiB[axB] < face + 21) or (sg < 0 and loB[axB] > face - 21):
                if os.environ.get('TPM_FAST_DEBUG'):
                    print('    corner: B too short', A, B, m.tolist())
                continue
            o = np.zeros(3); o[k] = plane; o[axB] = face; o[j] = cA[j]
            jv = np.zeros(3); jv[j] = 1.0
            br = corner_mesh(o, n, m, jv)
            if not free(br, 'fixed', {A, B}):
                if os.environ.get('TPM_FAST_DEBUG'):
                    print('    corner: bracket not free', A, B, m.tolist(), BLK[-3:])
                continue
            sc = []
            ok = True
            for cpt, dd, prof in ((o - 10 * n + 3 * m, -m, A), (o + 10 * m - 3 * n, n, B)):
                f = try_tnut(None, prof, cpt, dd, 'M5', seat=3.0)
                if f is None:
                    if os.environ.get('TPM_FAST_DEBUG'):
                        print('    corner: no T-nut', A, B, prof, m.tolist(), WHY[-3:], BLK[-3:])
                    ok = False; break
                h = np.array(f['p'])
                if not free(cyl(tuple(h - 6.0 * dd), tuple(h - 0.02 * dd), 4.6, 24), 'fixed', {A, B}):
                    if os.environ.get('TPM_FAST_DEBUG'):
                        print('    corner: no key room', A, B, prof, m.tolist(), BLK[-3:])
                    ok = False; break
                sc.append(f)
            if not ok:
                continue
            nuts = [tnut_mesh(np.array(f['q']), np.array(f['d']), f['ax'], f['side']) for f in sc]
            if any((t ^ x).volume() > 1e-3 for t in taken for x in nuts):
                if os.environ.get('TPM_FAST_DEBUG'):
                    print('    corner: T-nut in a taken place', A, B, m.tolist())
                continue
            return dict(type='corner', size='M5', o=o.tolist(), n=list(map(float, n)), m=m.tolist(), j=jv.tolist(), screws=sc,
                        p=sc[0]['p'], d=sc[0]['d'], L=sc[0]['L'], a=A, b=B)
        return None

    def endtap(A, B):
        """rev. 0.16c: where no angle bracket finds room between a post standing on a profile and that profile (the
        bracket's place taken in front, the profile too short behind): an M5 countersunk screw from under the plywood,
        through the lying profile, into the post's end (the core's bore 4.2 mm tapped M5), as the plywood is held"""
        axA, cA, loA, hiA = PT.slot_section(by[A].mesh)
        if axA != 2 or abs(bbs[A][2] - bbs[B][5]) > 0.05 or abs(bbs[B][2] - SUP.PLATE_Z[1]) > 0.05:
            return None
        z0 = float(SUP.PLATE_Z[0])
        thick = float(bbs[B][5] - z0)
        L = next((x for x in LENGTHS if x >= thick + 10.0), None)
        if L is None:
            return None
        p = np.array([cA[0], cA[1], z0])
        d = np.array([0.0, 0.0, 1.0])
        m = screw_mesh(p, d, 'M5', L, csk=True)
        tile = SUP.tile_name(SUP.tile_of(float(cA[0]), float(cA[1])))         # rev. 0.18e
        if not free(m, 'fixed', {A, B, tile}):
            if os.environ.get('TPM_FAST_DEBUG'):
                print('    endtap: not free', A, B, BLK[-2:])
            return None
        return dict(type='tap', size='M5', p=p.tolist(), d=d.tolist(), L=L, csk=True, a=B, b=A, tA=round(thick, 2), ears=[],
                    through=[tile])

    def try_grub(rod, holder):
        """a set screw M3 radially through the holder's wall onto the rod (a heat-set insert in a printed holder, a
        thread in a metal one; a boss where the wall is thin)"""
        V = np.asarray(by[rod].mesh.to_mesh().vert_properties)[:, :3].astype(float)
        c = V.mean(0)
        _, sv, Vt = np.linalg.svd(V - c, full_matrices=False)
        ax = Vt[0]
        t = (V - c) @ ax
        hb = bbs[holder]
        H = np.asarray(by[holder].mesh.to_mesh().vert_properties)[:, :3].astype(float)
        th = (H - c) @ ax
        lo, hi = max(t.min(), th.min()), min(t.max(), th.max())
        if hi - lo < 1.0:
            WHY.append('g-span'); return None
        rr = float(np.sqrt(np.maximum(0, ((V - c) - np.outer(t, ax)) ** 2).sum(1)).max())
        gs = 'M2' if rr < 2.4 else 'M3'
        S = SIZE[gs]
        cands = []
        for k in range(3):
            u = np.zeros(3); u[k] = 1.0
            u = u - (u @ ax) * ax
            if np.linalg.norm(u) < 0.5:
                continue
            u /= np.linalg.norm(u)
            cands += [u, -u]
        for tm_ in (0.5 * (lo + hi), lo + 0.35 * (hi - lo), lo + 0.65 * (hi - lo)):
            cc = c + tm_ * ax
            for u in cands:
                s0 = cc + rr * u
                tH = ray_len(holder, s0 + 0.02 * u, u)
                if tH < 0.5:
                    WHY.append('g-nowall'); continue
                outer = s0 + tH * u
                printed = not is_metal(holder)
                wall = tH
                ear = None
                need = S['li'] + 1.5 if printed else 1.5 * S['d']
                if wall < need:
                    if not printed or not growable(holder):
                        WHY.append('g-thin'); continue
                    outer = s0 + need * u
                    ok, ear = column(holder, s0 + 0.02 * u, outer, S['ri'] + WALL_B, rod)
                    if not ok:
                        WHY.append('g-ear'); continue
                    wall = need
                else:
                    ok, ear = column(holder, s0 + 0.02 * u, outer - 0.02 * u, (S['ri'] + WALL_B) if printed else S['d'] / 2 + 0.8, rod)
                    if not ok:
                        WHY.append('g-wall'); continue
                if not free(cyl(tuple(outer + 0.02 * u), tuple(outer + 6.0 * u), S['d'] / 2 + 0.5, 16), by[holder].mov, {holder}):
                    WHY.append('g-key'); continue       # the hex key's way
                L = max([x for x in [2, 3, 4, 5, 6, 8, 10, 12, 16, 20] if x <= wall - 0.3] or [0])
                if L < 2:
                    WHY.append('g-short'); continue
                # rev. 0.16d: the screw's own way in, the holder beyond its face too, for the screw as long as it is (0.16d's
                # first plan checked a nominal 12 mm and put a 20 mm screw under the pulley's rim); where the longest
                # screw the wall takes has no way in, a shorter one sits deeper in the same hole (not under 4 mm)
                Ls = [x for x in [L, 8, 6, 5, 4] if x <= L]
                L = next((x for x in Ls if grub_way_free(outer, u, gs, float(x), holder, rod)), 0)
                if not L:
                    WHY.append('g-way'); continue
                g = dict(type='grub', size=gs, p=(s0 + L * u).tolist(), d=(-u).tolist(), L=L, a=holder, b=rod,
                         ears=[[holder, ear]] if ear is not None else [])
                if printed:
                    g['q'] = outer.tolist(); g['li'] = S['li']
                return [g]
        return None

    C_IN = np.array([0.0, -130.0, 70.0])
    _CT = []

    def enclosed_g(q):
        if not _CT:
            ms_ = [geo.to_arrays(p_.mesh) for p_ in ps if p_.group == 'case']
            Vs, Fs, off = [], [], 0
            for V_, F_ in ms_:
                Vs.append(V_); Fs.append(F_ + off); off += len(V_)
            _CT.append(trimesh.Trimesh(np.vstack(Vs), np.vstack(Fs), process=False))
        dirs = [np.array(v, float) for v in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))]
        dirs += [np.array((sx, sy, sz), float) / math.sqrt(3) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
        return int(_CT[0].ray.intersects_any(np.repeat([q], len(dirs), 0), np.array(dirs)).sum())

    def inner_side(head, other):
        """the other part lies on the outer side of the panel (its head then is inside the case); by the panel's
        thickness axis and which side of it is the more enclosed by the case"""
        ch, co = (bbs[head][:3] + bbs[head][3:]) / 2, (bbs[other][:3] + bbs[other][3:]) / 2
        k = int(np.argmin(bbs[head][3:] - bbs[head][:3]))
        e = np.zeros(3); e[k] = 1.0
        side_other = np.sign(co[k] - ch[k]) or 1.0
        q_in = ch - side_other * e * ((bbs[head][3 + k] - bbs[head][k]) / 2 + 8.0)
        q_out = ch + side_other * e * ((bbs[head][3 + k] - bbs[head][k]) / 2 + 8.0)
        return enclosed_g(q_in) > enclosed_g(q_out)

    def rodlike(n):
        bm = by[n].bom or ''
        if not (ROD.search(n) or bm.startswith(('rod', 'pin', 'shaft'))) or by[n].kind not in ('buy', 'cut') or not by[n].mat.startswith(METAL):
            return False
        e = np.sort(bbs[n][3:] - bbs[n][:3])
        return e[2] >= 2.5 * e[1] and e[1] <= 1.3 * e[0] + 0.5

    def dominant(normals, k=0):
        """the k-th largest cluster of normals (within 8 deg): (mean normal, mask)"""
        left = np.ones(len(normals), bool)
        for _ in range(k + 1):
            best, cnt = None, -1
            idx = np.nonzero(left)[0]
            if not len(idx):
                return normals[0], np.zeros(len(normals), bool)
            for nrm in normals[idx[:: max(1, len(idx) // 200)]]:
                c = int((((normals @ nrm) > math.cos(math.radians(8))) & left).sum())
                if c > cnt:
                    best, cnt = nrm, c
            sel = ((normals @ best) > math.cos(math.radians(8))) & left
            left &= ~sel
        n = normals[sel].mean(0)
        return n / np.linalg.norm(n), sel

    def fasten(a, b, size, prefer, gap=0.0):
        """one or two fasteners for the joint a-b; prefer: kinds in order"""
        out = []
        for head, other, kc in ((a, b, 0), (b, a, 0), (a, b, 1), (b, a, 1), (a, b, 2), (b, a, 2)):
            if is_profile(head):
                WHY.append('prof-head'); continue
            if by[head].group == 'case' and not head.startswith(('case standoff', 'case seam plate', 'case lip')) and \
                    not inner_side(head, other):
                WHY.append('case-head'); continue          # the panels' outer faces carry the ornament
            pts, nrm = patch(head, other, tol=max(0.2, (gap or 0) + 0.15))
            if pts is None or len(pts) < 5:
                WHY.append('patch'); continue
            n, sel = dominant(nrm, kc)
            P_ = pts[sel]
            if len(P_) < 5:
                WHY.append('patch2'); continue
            ctr = P_.mean(0)
            order = np.argsort(((P_ - ctr) ** 2).sum(1))
            span = np.ptp(P_, axis=0).max()
            want = 2 if span >= 4 * SIZE['M5' if is_profile(other) else size]['dk'] else 1
            found = []
            for idx in order[:: max(1, len(order) // 150)]:
                p = P_[idx]
                if any(np.linalg.norm(np.array(f['_c']) - p) < 2.2 * SIZE[f['size']]['dk'] for f in found):
                    continue
                if is_profile(other):
                    f = try_tnut(head, other, p, n)
                else:
                    f = try_screw(head, other, p, n, size, prefer)
                if f:
                    f['_c'] = p.tolist(); f['a'], f['b'] = head, other
                    found.append(f)
                    if len(found) == 1 and want == 2:
                        # the second: as far as possible from the first
                        far = np.argsort(-((P_ - p) ** 2).sum(1))
                        for jdx in far[:: max(1, len(far) // 120)]:
                            p2 = P_[jdx]
                            if np.linalg.norm(p2 - p) < 2.2 * SIZE[f['size']]['dk']:
                                break
                            f2 = try_tnut(head, other, p2, n) if is_profile(other) else try_screw(head, other, p2, n, size, prefer)
                            if f2:
                                f2['_c'] = p2.tolist(); f2['a'], f2['b'] = head, other
                                found.append(f2)
                                break
                    break
            if found:
                out = found
                break
        if not out:
            out = lugged(a, b, size, prefer, gap)
        if not out:
            out = brute(a, b, size, prefer)
        return out

    def brute(a, b, size, prefer):
        """along the machine's axes: a line through both parts where one follows the other (gap <= 0.5 mm), a screw
        along it -- for stacks whose touching faces are small or not the largest"""
        ba, bb_ = bbs[a], bbs[b]
        lo, hi = np.maximum(ba[:3], bb_[:3]) - 6.0, np.minimum(ba[3:], bb_[3:]) + 6.0
        for k in range(3):
            j1, j2 = [x for x in range(3) if x != k]
            for sgn in (1.0, -1.0):
                d = np.zeros(3); d[k] = sgn
                for head, other in ((a, b), (b, a)):
                    if is_profile(head) or (by[head].group == 'case' and not head.startswith(('case standoff', 'case seam plate', 'case lip'))
                                            and not inner_side(head, other)):
                        continue
                    for sz in ([size, 'M2'] if size == 'M3' else [size]):
                        for u in np.linspace(lo[j1], hi[j1], 7):
                            for v in np.linspace(lo[j2], hi[j2], 7):
                                o = np.zeros(3); o[k] = (lo[k] - 40.0) if sgn > 0 else (hi[k] + 40.0); o[j1] = u; o[j2] = v
                                Lh, _, _ = tm(head).ray.intersects_location([o], [d])
                                Lo, _, _ = tm(other).ray.intersects_location([o], [d])
                                if not len(Lh) or not len(Lo):
                                    continue
                                th = np.sort((Lh - o) @ d); to = np.sort((Lo - o) @ d)
                                # the head part's exit followed by the other part's entry
                                for e_ in th[1::2]:
                                    nxt = to[(to >= e_ - 0.05)]
                                    if len(nxt) and nxt[0] - e_ <= 0.5:
                                        p = o + e_ * d
                                        f = try_screw(head, other, p, d, sz, prefer + ['pt', 'nut'])
                                        if f:
                                            f['a'], f['b'] = head, other
                                            WHY.append('brute')
                                            return [f]
        return []

    def lugged(a, b, size, prefer, gap):
        """a lug grown from the printed part beside its contact, flat on the other part's face, and the screw through
        the lug (where the contact itself has no room for a screw: a rod, a slot, a neighbour over it)"""
        for head, other in ((a, b), (b, a)):
            if not growable(head) or is_profile(head) or by[head].mov != 'fixed':
                continue
            pts, nrm = patch(head, other, tol=max(0.2, (gap or 0) + 0.15))
            if pts is None or len(pts) < 5:
                continue
            n, sel = dominant(nrm)
            P_ = pts[sel]
            if len(P_) < 5:
                continue
            sz = 'M5' if is_profile(other) else size
            S = SIZE[sz]
            r = S['dk'] / 2 + 0.8
            t = max(3.0, S['d'] + 0.5)
            _, e1, e2 = _frame(n)
            ctr = P_.mean(0)
            if is_profile(other):
                ax, c, lo, hi = PT.slot_section(by[other].mesh)
            cands = []
            for k in range(16):
                u = math.cos(k * math.pi / 8) * e1 + math.sin(k * math.pi / 8) * e2
                pc = P_[np.argmax((P_ - ctr) @ u)]           # the patch's edge in direction u
                for dist in (r + 0.5, r + 3.0, r + 6.0, r + 10.0):
                    q = pc + dist * u
                    if is_profile(other):
                        kk = int(np.argmax(np.abs(n)))
                        jj = 3 - ax - kk
                        if jj < 0 or jj > 2 or kk == ax:
                            continue
                        q = q.copy(); q[jj] = c[jj]
                    cands.append((float(np.linalg.norm(q - pc)), pc, q))
            cands.sort(key=lambda x: x[0])
            for _, pc, q in cands:
                # the other part's face under the lug (a profile: its face beside the slot)
                qq = q
                if is_profile(other):
                    qq = q.copy(); qq[jj] = c[jj] + 7.0
                loc, _, _ = tm(other).ray.intersects_location([qq - 0.3 * n], [n])
                if not len(loc) or ((loc - qq) @ n).min() > 0.3 or ((loc - qq) @ n).max() < -0.35:
                    if os.environ.get('TPM_FAST_DEBUG'):
                        print('    L-face', head, other, np.round(q, 2), np.round(n, 2), np.round((loc - q) @ n, 2) if len(loc) else None)
                    WHY.append('L-face'); continue
                sp = ['lug', (pc - 0.02 * n).tolist(), (q - 0.02 * n).tolist(), n.tolist(), r, t]
                lug = ear_mesh(sp) - by[head].mesh
                if lug.is_empty() or not free(lug, by[head].mov, {head}):
                    WHY.append('L-free'); continue
                m0 = by[head].mesh
                by[head].mesh = m0 + ear_mesh(sp)
                TM.pop(head, None)
                try:
                    f = try_tnut(head, other, q, n) if is_profile(other) else try_screw(head, other, q, n, size, prefer)
                finally:
                    by[head].mesh = m0
                    TM.pop(head, None)
                if f:
                    f['ears'] = f.get('ears', []) + [[head, sp]]
                    f['a'], f['b'] = head, other
                    WHY.append('lug')
                    return [f]
        return []

    res, fails = [], []
    # a checkpoint after every joint: the cloud machine may restart in the middle of the plan (about 15 minutes)
    import hashlib as _hl
    CK = os.path.join(ROOT, 'gen', 'model', 'fasteners_ck.json')
    ck_sig = _hl.md5(repr(ONLY).encode() + CK_VERSION.encode()).hexdigest()     # new joints are planned, done ones kept
    DONE = set()
    ck_extra = dict(redundant=[], pressed=[], plates=[])
    if os.path.exists(CK) and not os.environ.get('TPM_FAST_FRESH'):
        try:
            ck = json.load(open(CK, encoding='utf-8'))
        except Exception:
            ck = {}
        if ck.get('sig') == ck_sig:
            DONE = set(ck['done'])
            res.extend(ck['res']); fails.extend(ck['fails'])
            ck_extra = dict(redundant=ck['redundant'], pressed=ck['pressed'], plates=ck['plates'])
            for g in res:
                for m in [x[2] for x in parts_of(g, 0)]:
                    taken.append(m)
                for sp in g.get('ears', []):
                    EARS.setdefault(sp[0], []).append(ear_mesh(sp[1:]))
            print(f'  checkpoint: {len(DONE)} steps done, {len(res)} fasteners', flush=True)
            # entries of the checkpoint that a moving part reaches (states added to the sweep since): planned again
            bad = []
            ME = []
            REFUSED = assembly_refused()      # rev. 0.16d: the order of assembly is the judge of a nut's or set screw's way
            if os.environ.get('TPM_FAST_DEBUG'):
                print('  checkpoint: refused by the order of assembly:', sorted(k_[1:3] for k_ in REFUSED), flush=True)
            for g in res:
                if g['type'] in ('csk', 'self') or 'rail MGN' in g['a'] or 'rail MGN' in g['b']:
                    continue                    # under the plywood; in a rail under its carriages (checks.EXTRA)
                host = g['b'] if g['b'] in by else g['a']
                mv = by[host].mov if host in by else 'fixed'
                ms = [x[2] for x in parts_of(g, 0)] + [ear_mesh(sp[1:]) for sp in g.get('ears', [])]
                if any(not reach_free(m, mv, {g['a'], g['b']}) for m in ms):
                    bad.append(g); continue
                if mv != 'fixed' and host in by and any(not carried_free(m, host, {g['a'], g['b']}) for m in ms):
                    bad.append(g); continue
                if g['type'] == 'grub' and g['a'] in by and g['b'] in by and _fkey(g) in REFUSED:
                    u_ = -np.asarray(g['d'], float)
                    s0_ = np.asarray(g['p'], float) - g['L'] * u_
                    outer_ = s0_ + ray_len(g['a'], s0_ + 0.02 * u_, u_) * u_
                    if os.environ.get('TPM_FAST_DEBUG'):
                        print('    grub way of', g['a'], '| outer', np.round(outer_, 2).tolist(), flush=True)
                    if not grub_way_free(outer_, u_, g['size'], g['L'], g['a'], g['b']):
                        print(f'  checkpoint: the set screw of {g["a"]} | {g["b"]} cannot be put in (its way), planned again', flush=True)
                        bad.append(g); continue
                if g['type'] == 'nut' and g['a'] in by and g['b'] in by and _fkey(g) in REFUSED:
                    if not ME:
                        ME.extend([[y[2] for y in parts_of(x, 0)] for x in res])
                    gi = next(i_ for i_, x in enumerate(res) if x is g)
                    t_save = list(taken)
                    taken[:] = [m_ for i_, ms_ in enumerate(ME) if i_ != gi for m_ in ms_]
                    ok_way = nut_way_free(g['q'], g['d'], g['size'], g['L'], {g['a'], g['b']})
                    taken[:] = t_save
                    if not ok_way:
                        print(f'  checkpoint: the nut of {g["a"]} | {g["b"]} cannot be put on (its way), planned again', flush=True)
                        bad.append(g); continue
                if g['type'] in ('insert', 'tap', 'nut', 'pt', 'clamp') and g['a'] in by and g['b'] in by:
                    if not ME:
                        ME.extend([[y[2] for y in parts_of(x, 0)] for x in res])
                    gi = next(i_ for i_, x in enumerate(res) if x is g)
                    t_save = list(taken)
                    taken[:] = [m_ for i_, ms_ in enumerate(ME) if i_ != gi for m_ in ms_]
                    ok_acc = access(g, g['a'], g['b'])
                    taken[:] = t_save
                    if not ok_acc:
                        bad.append(g); continue
                if any(sp[0] in by and by[sp[0]].mov != 'fixed' and sp[0] != 'font ring' and
                       (ear_mesh(sp[1:]) - (by[g['a']].mesh + by[g['b']].mesh).hull()).volume() > max(0.05, 0.1 * (ear_mesh(sp[1:]) - by[sp[0]].mesh).volume())
                       for sp in g.get('ears', []) if g['a'] in by and g['b'] in by):
                    bad.append(g); continue
                # a boss or a lug must grow out of its part (not float beside it)
                if any(sp[0] in by and (ear_mesh(sp[1:]) ^ by[sp[0]].mesh).volume() < 0.5 for sp in g.get('ears', [])):
                    bad.append(g)
            if bad:
                plate_of = {pl['name']: pl for pl in ck_extra['plates']}
                drop_keys = set()
                for g in bad:
                    if g['a'] in plate_of:
                        pl = plate_of[g['a']]
                        drop_keys |= {f'seam|{pl["a"]}|{pl["b"]}', f'seam|{pl["b"]}|{pl["a"]}'}
                    else:
                        drop_keys |= {f'joint|{g["a"]}|{g["b"]}', f'joint|{g["b"]}|{g["a"]}', f'corner|{g["a"]}|{g["b"]}', f'corner|{g["b"]}|{g["a"]}'}
                bad_pl = {k_.split('|', 1)[1] for k_ in drop_keys if k_.startswith('seam|')}
                gone_pl = {pl['name'] for pl in ck_extra['plates'] if f'{pl["a"]}|{pl["b"]}' in bad_pl or f'{pl["b"]}|{pl["a"]}' in bad_pl}
                keep = [g for g in res if not ({f'joint|{g["a"]}|{g["b"]}', f'corner|{g["a"]}|{g["b"]}'} & drop_keys) and g['a'] not in gone_pl]
                res[:] = keep
                ck_extra['plates'] = [pl for pl in ck_extra['plates'] if pl['name'] not in gone_pl]
                DONE -= drop_keys
                # rev. 0.16d: their joints are planned again whatever the registry calls them now (a set screw kept from
                # an older plan on a joint the registry calls flex: dropped, it was never put back)
                FORCED.update(frozenset((g['a'], g['b'])) for g in bad)
                taken.clear(); EARS.clear()
                for g in res:
                    for m in [x[2] for x in parts_of(g, 0)]:
                        taken.append(m)
                    for sp in g.get('ears', []):
                        EARS.setdefault(sp[0], []).append(ear_mesh(sp[1:]))
                print(f'  checkpoint: {len(bad)} fasteners in the reach of moving parts, their joints planned again: '
                      + ', '.join(sorted({g['a'] + ' | ' + g['b'] for g in bad}))[:600], flush=True)

    redundant, pressfit, plates = ck_extra['redundant'], ck_extra['pressed'], ck_extra['plates']

    def save_ck():
        tmp = CK + '.tmp'
        json.dump(dict(sig=ck_sig, done=sorted(DONE), res=res, fails=fails, redundant=redundant, pressed=pressfit, plates=plates),
                  open(tmp, 'w', encoding='utf-8'), ensure_ascii=False)
        os.replace(tmp, CK)

    def put(got):
        for g in got:
            g.pop('_c', None)
            for m in [x[2] for x in parts_of(g, 0)]:
                taken.append(m)
            ser = []
            for n_, sp in g.get('ears', []):
                if sp is None:
                    continue
                EARS.setdefault(n_, []).append(ear_mesh(sp))
                ser.append([n_] + sp)
            g['ears'] = ser
            res.append(g)

    # the profiles among themselves: angle brackets (the frame is one ground body: its pairs are not in the registry)
    profs = [] if ONLY else [p.name for p in ps if is_profile(p.name)]
    for ia, A in enumerate(profs):
        for B in profs[ia + 1:]:
            ba, bb = bbs[A], bbs[B]
            ov = np.minimum(ba[3:], bb[3:]) - np.maximum(ba[:3], bb[:3])
            if (ov < -0.05).any() or (ov > 0.05).sum() != 2:
                continue
            k = int(np.argmin(ov))
            if f'corner|{A}|{B}' in DONE:
                continue
            got = None
            for X_, Y_ in ((A, B), (B, A)):
                bx, by_ = bbs[X_], bbs[Y_]
                axX = PT.slot_section(by[X_].mesh)[0]
                if axX != k:
                    continue
                n = np.zeros(3); n[k] = 1.0 if bx[3 + k] <= by_[k] + 0.05 else -1.0
                got = corner(X_, Y_, n)
                if got:
                    break
            if not got:
                for X_, Y_ in ((A, B), (B, A)):
                    got = endtap(X_, Y_)
                    if got:
                        break
                if got:
                    put([got]); print(f'  {A} | {B}: end tap M5x{got["L"]} from under the plywood', flush=True)
                    DONE.add(f'corner|{A}|{B}')
                    if not ONLY:
                        save_ck()
                    continue
            if got:
                put([got]); print(f'  {A} | {B}: corner', flush=True)
            else:
                fails.append(dict(a=A, b=B, fastener='corner bracket')); print('  no room:', A, '|', B, '| corner', flush=True)
            DONE.add(f'corner|{A}|{B}')
            if not ONLY:
                save_ck()

    todo = []
    for j in joints:
        if j['a'] not in by or j['b'] not in by:
            continue                                # rev. 0.16d: a part printed with another now (parts.build)
        if frozenset((j['a'], j['b'])) in FORCED and (j['type'] != 'rigid' or j['status'] not in ('described', 'missing')):
            j = dict(j, type='rigid', status='described', fastener=j.get('fastener') or '')
        if frozenset((j['a'], j['b'])) in RIGID_REMODELED and j['type'] == 'flex':
            # rev. 0.16d: a seat the registry calls flex only because the model rebuilds one of the parts from state to
            # state (the tape on the pulley, the sheet by the paper guide): from a plan made anew these lost their
            # fasteners (a plan from nothing gave 384 places for 414)
            j = dict(j, type='rigid', status='described', fastener=j.get('fastener') or '')
        if 'font ring' in (j['a'], j['b']) and any(x.startswith('type block ') for x in (j['a'], j['b'])):
            # rev. 0.16c: the block's adjusting screw (M2 from below through the ring's rim) is the block's fastener;
            # the registry calls the pair flex (the blocks are set by it), the plan must not skip it
            j = dict(j, type='rigid', status='described', fastener='screw M2')
        if j['type'] != 'rigid' or (j['status'] not in ('described', 'missing') and not j.get('built')):
            continue
        if j.get('fastener') == 'via':
            j = dict(j, fastener=None, status='missing')
        if (j.get('note') or '').startswith(CASE_SEAM):
            continue
        f = j.get('fastener') or ''
        if f in ('press', 'key', 'print', 'E-clip', 'seat', 'solder', 'via', 'thread M4', 'thread M3', 'snap', 'glue', 'hook', 'rivet', 'pin', 'dovetail'):
            continue
        if j['a'] not in by or j['b'] not in by:
            continue
        if ONLY and not any(o in (j['a'], j['b']) for o in ONLY):
            continue
        if is_profile(j['a']) and is_profile(j['b']):
            continue
        if any(x.startswith('code comb') for x in (j['a'], j['b'])) and 'font ring' in (j['a'], j['b']):
            continue                                     # the comb is pressed onto its two pins (rules.py)
        if (SUP.is_base(j['a']) or SUP.is_base(j['b'])) and not (is_profile(j['a']) or is_profile(j['b'])):
            continue                                     # feet.py (base_sync)
        todo.append(j)
    # a joint whose two parts are already one body (through joints built in the model or fasteners set before it) needs
    # no fastener of its own: two cams side by side on the shaft, a block in its ring that sits in the shuttle's socket
    par = {}

    def root(x):
        par.setdefault(x, x)
        while par[x] != x:
            par[x] = par[par[x]]
            x = par[x]
        return x

    def join(x, y):
        par[root(x)] = root(y)
    for j in joints:
        if j['type'] == 'rigid' and not j.get('built') and j.get('source') != 'auto:fastener' and \
                (j['status'] == 'modeled' or j.get('fastener') in ('press', 'key')):
            join(j['a'], j['b'])
    for g in ('frame front', 'frame back', 'frame side -1', 'frame side +1'):
        join(g, 'frame front')
    for e in res:
        join(e['a'], e['b'])
    for e in pressfit:
        join(e['a'], e['b'])
    todo.sort(key=lambda j: (j['status'] == 'missing', not j.get('fastener')))
    pending = [None]
    nstep = [0]

    def step(key):
        """the previous step is done: into the checkpoint"""
        if pending[0] is not None and not ONLY:
            DONE.add(pending[0]); save_ck()
        pending[0] = key
        nstep[0] += 1
        if nstep[0] % 8 == 0:                 # memory: the meshes' search trees of trimesh grow with every query
            TM.clear(); PATCH.clear()
            import gc as _gc; _gc.collect()
    for j in todo:
        a, b, f = j['a'], j['b'], j.get('fastener') or ''
        if f'joint|{a}|{b}' in DONE:
            continue
        step(f'joint|{a}|{b}')
        if root(a) == root(b) and (j['status'] == 'missing' or not f):
            redundant.append(dict(a=a, b=b, fastener=f))
            continue
        size = 'M2' if 'M2' in f else 'M3'
        prefer = ['insert', 'tap', 'pt', 'nut'] if 'insert' in f or not f else ['tap', 'insert', 'pt', 'nut']
        if (a, b) in MANUAL or (b, a) in MANUAL:
            got = MANUAL.get((a, b)) or MANUAL.get((b, a))
        elif SUP.is_base(a) or SUP.is_base(b):
            # rev. 0.18e: a tile of the base under a profile -- the M5 of supports.profile_m5 in it
            prof = a if is_profile(a) else b
            tile = b if prof == a else a
            got = []
            for k_, pr_, x_, y_ in SUP.profile_m5():
                if pr_ != prof or SUP.tile_name(k_) != tile:
                    continue
                g = try_tnut(tile, prof, np.array([x_, y_, 0.0]), np.array([0, 0, 1.0]), 'M5', csk=True)
                if g:
                    g['a'], g['b'] = tile, prof
                    got.append(g)
        elif 'rail MGN7' in a or 'rail MGN7' in b:
            # rev. 0.16b: MGN7 -- M2 x 6 through the rail's counterbores every 15 mm into the tapped plate
            rail = a if 'rail MGN7' in a else b
            base = b if rail == a else a
            rb = bbs[rail]
            ax = int(np.argmax(rb[3:] - rb[:3]))
            got = []
            Lr = rb[3 + ax] - rb[ax]
            for t in np.arange(rb[ax] + (Lr - 15.0 * int(Lr // 15)) / 2 + 7.5, rb[3 + ax] - 7.4, 15.0):
                p = (rb[:3] + rb[3:]) / 2; p[ax] = t; p[2] = rb[2]
                S = SIZE['M2']
                h = p.copy(); h[2] = rb[5] - S['k'] - 0.2       # rev. 0.16d: the head under the rail's top (it stood 0.4 mm over it, in the carriage)
                if is_metal(base) and ray_len(base, p + np.array([0, 0, -0.05]), np.array([0, 0, -1.0])) >= 3.0:
                    got.append(dict(type='tap', size='M2', p=h.tolist(), d=[0.0, 0.0, -1.0], L=6, tA=round(h[2] - p[2], 2), a=rail, b=base, ears=[]))
        elif RAILS_RE in a or RAILS_RE in b:
            rail = a if RAILS_RE in a else b
            beam = b if rail == a else a
            rb = bbs[rail]
            got = []
            for t in np.arange(rb[0] + 12.5, rb[3] - 12.4, 25.0):
                p = np.array([t, (rb[1] + rb[4]) / 2, rb[2]])
                g = try_tnut(rail, beam, p, np.array([0, 0, -1.0]), 'M3', seat=rb[5] - rb[2] - 3.4)
                if g:
                    g['a'], g['b'] = rail, beam
                    got.append(g)
        elif 'lever keeper' in (a, b):
            # rev. 0.16b: the keeper (a strip 3 mm wide: no hole fits in it) is clamped by the wide washer of a screw for
            # plastics beside it, in the bracket's top
            br = b if a == 'lever keeper' else a
            kb_, bb2 = bbs['lever keeper'], bbs[br]
            x_ = (bb2[0] + bb2[3]) / 2
            y_ = kb_[4] + 2.7
            p_ = np.array([x_, y_, bb2[5]])
            got = []
            for dx_ in (0.0, -3.0, 3.0, -4.5, 4.5):
                for sy_ in (1.0, -1.0):
                    yy_ = kb_[4] + 2.7 if sy_ > 0 else kb_[1] - 2.7
                    xx_ = x_ + dx_
                    if not (bb2[1] < yy_ - 2.6 and yy_ + 2.6 < bb2[4] and bb2[0] < xx_ - 2.6 and xx_ + 2.6 < bb2[3]):
                        continue
                    e_ = dict(type='clamp', size='M3', p=[xx_, yy_, kb_[5] + 0.8], d=[0.0, 0.0, -1.0], L=8, washer=[xx_, yy_, kb_[5]],
                              a='lever keeper', b=br, ears=[])
                    if all(free(m_, 'fixed', {'lever keeper', br}) for _, _, m_, _ in parts_of(e_, 0)):
                        got = [e_]
                        break
                if got:
                    break
        elif 'font ring' in (a, b) and any(x.startswith('type block') for x in (a, b)):
            # rev. 0.16b: the block's adjusting screw -- an M2 for plastics from under the ring's lower rim up into the
            # block's foot (the block is set in its socket by it once, on its own ring); from above if there is no room
            blk = a if a.startswith('type block') else b
            Vs = np.asarray(by['shaft'].mesh.to_mesh().vert_properties)[:, :3]
            ax0 = Vs[:, :2].mean(0)
            bb_ = bbs[blk]
            Vb = np.asarray(by[blk].mesh.to_mesh().vert_properties)[:, :3]
            u_ = Vb[:, :2].mean(0) - ax0; u_ /= np.linalg.norm(u_)
            got = []
            # rev. 0.16c: deeper into the rim and a little aside too (block 7: the ribbon vibrator's fork, thicker since
            # 0.16b, takes the boss's place over it at the rim's edge)
            t_ = np.array([-u_[1], u_[0]])
            for rr, tt in [(56.8, 0.0), (56.5, 0.0), (57.1, 0.0)] + [(r_, t2) for r_ in (56.2, 55.9, 56.5) for t2 in (-1.5, 1.5, -2.5, 2.5)]:
                for zz, dz in ((bb_[2], 1.0), (bb_[5], -1.0)):
                    q_ = np.array([ax0[0] + rr * u_[0] + tt * t_[0], ax0[1] + rr * u_[1] + tt * t_[1], zz])
                    f_ = try_screw('font ring', blk, q_, np.array([0.0, 0.0, dz]), 'M2', ['pt'])
                    if f_:
                        f_['a'], f_['b'] = 'font ring', blk
                        got = [f_]
                        break
                if got:
                    break
        elif rodlike(a) != rodlike(b):
            rod = a if rodlike(a) else b
            got = try_grub(rod, b if rod == a else a) or fasten(a, b, size, prefer, j.get('gap') or 0.0)
            if not got:
                # an axle with no room for a set screw sits in its bore with interference (as the design's other axles do)
                pressfit.append(dict(a=a, b=b, fastener=f))
                join(a, b)
                print(f'  {a} | {b}: press (no room for a set screw)', flush=True)
                WHY.clear(); BLK.clear()
                continue
        else:
            got = fasten(a, b, size, prefer, j.get('gap') or 0.0)
            if not got and size == 'M3':
                # rev. 0.16c: the registry says M3 of small brackets and cheeks by habit; where it finds no room, M2
                WHY.clear(); BLK.clear()
                got = fasten(a, b, 'M2', prefer, j.get('gap') or 0.0)
                if got:
                    print(f'  {a} | {b}: M2 instead of M3', flush=True)
        if not got:
            fails.append(dict(a=a, b=b, fastener=f, note=j.get('note', '')))
            from collections import Counter as _C
            print('  no room:', a, '|', b, '|', f, dict(_C(WHY)), _C(BLK).most_common(4), flush=True)
            WHY.clear(); BLK.clear()
            continue
        WHY.clear(); BLK.clear()
        put(got)
        join(a, b)
        print(f'  {a} | {b}: ' + ', '.join(f"{g['type']} {g['size']}x{g['L']}" for g in got), flush=True)
    # ------------------------------------------------------------- the case's seams: plates and angles inside (rev. 0.16b)
    # Two panels of the case meet in a seam: in one plane (the cuts of a long wall, a deck), a strip 26 x 12 x 3 lies
    # across the seam on the inner faces; at a corner, an angle 14 x 14 x 12 x 3 in the inner corner. Each is held to each
    # panel by an M3 from inside into a short insert M3x3 in the panel (4 mm: 1 mm of skin is left on the ornament).
    if not ONLY or os.environ.get('TPM_FAST_CASE'):
        C0 = np.array([0.0, -130.0, 70.0])

        def thick_axis(P_, x):
            best = None
            for k in range(3):
                e = np.zeros(3); e[k] = 1.0
                t = ray_len(P_, x - 0.6 * e, e) if True else 0
                t2 = ray_len(P_, x + 0.6 * e, -e)
                tt = max(t, t2)
                if tt > 0.5 and (best is None or tt < best[1]):
                    best = (k, tt)
            return best

        def inner_face(P_, x, w):
            """the panel's inner face (toward w) along the line through x"""
            loc, _, _ = tm(P_).ray.intersects_location([x - 30 * w], [w])
            if not len(loc):
                return None
            ds = np.sort((loc - x) @ w + 30.0)
            ds = ds[ds > 1e-6]
            if len(ds) < 2:
                return None
            return x + float(ds[1] - 30.0) * w           # in through the outer face, out through the inner one

        CASE_TM = None

        def enclosed(q):
            """how many of 14 rays from q meet the case (the inside of the case: nearly all)"""
            nonlocal CASE_TM
            if CASE_TM is None:
                ms_ = [geo.to_arrays(p_.mesh) for p_ in ps if p_.group == 'case']
                Vs, Fs, off = [], [], 0
                for V_, F_ in ms_:
                    Vs.append(V_); Fs.append(F_ + off); off += len(V_)
                CASE_TM = trimesh.Trimesh(np.vstack(Vs), np.vstack(Fs), process=False)
            dirs = [np.array(v, float) for v in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))]
            dirs += [np.array((sx, sy, sz), float) / math.sqrt(3) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
            hit = CASE_TM.ray.intersects_any(np.repeat([q], len(dirs), 0), np.array(dirs))
            return int(hit.sum())

        def seen(q):
            """rev. 0.16i: q is in sight from outside -- a ray up, or up and forward, leaves the case (the keyboard's well
            is open above: 14 rays mostly meet the case there too, and the plate of the deck and the right tower's wall
            was set on the deck, in sight)"""
            enclosed(q)
            dirs = np.array([(0.0, 0.0, 1.0), (0.0, -0.7071, 0.7071), (0.5, -0.5, 0.7071), (-0.5, -0.5, 0.7071)])
            return not bool(CASE_TM.ray.intersects_any(np.repeat([q], len(dirs), 0), dirs).all())

        def plate_part(name, mesh):
            q = PT.Part(name, 'case', 'print', mesh, (70, 80, 110), 'case_seam_plate', 'PETG')
            by[name] = q
            bbs[name] = np.array(mesh.bounding_box())
            TM.pop(name, None)
            return q

        def slab(o, u, v, w, lu, lv, t):
            pts = [tuple(o + a * u + b * v + c * w) for a in (0, lu) for b in (-lv / 2, lv / 2) for c in (0, t)]
            return geo.Manifold.hull_points(pts)

        seams = [j for j in joints if (j.get('note') or '').startswith(CASE_SEAM) and j['a'] in by and j['b'] in by]
        done_pairs = set()
        for pl in plates:                              # from the checkpoint
            m_ = _plate_mesh(pl)
            plate_part(pl['name'], m_)
            taken.append(m_)
        for j in seams:
            A, B = j['a'], j['b']
            if 'inlay' in A or 'inlay' in B or frozenset((A, B)) in done_pairs:
                continue
            _sf = [x for x in os.environ.get('TPM_FAST_SEAMS', '').split(',') if x]
            if _sf and not any(x in A or x in B for x in _sf):
                continue
            done_pairs.add(frozenset((A, B)))
            if f'seam|{A}|{B}' in DONE:
                continue
            step(f'seam|{A}|{B}')
            pts, nrm = patch(A, B, tol=max(0.2, (j.get('gap') or 0) + 0.15))
            if pts is None or len(pts) < 8:
                fails.append(dict(a=A, b=B, fastener='seam plate', note='стыка не найдено')); continue
            nAB, sel = dominant(nrm)
            P_ = pts[sel] if sel.sum() >= 8 else pts
            ta = thick_axis(A, P_.mean(0) - 0.8 * nAB)
            tb = thick_axis(B, P_.mean(0) + 0.8 * nAB)
            if ta is None or tb is None:
                fails.append(dict(a=A, b=B, fastener='seam plate', note='толщина панели не найдена')); continue
            ka, kb = ta[0], tb[0]
            wA = np.zeros(3); wA[ka] = 1.0 if C0[ka] > P_.mean(0)[ka] else -1.0
            wB = np.zeros(3); wB[kb] = 1.0 if C0[kb] > P_.mean(0)[kb] else -1.0
            # the inside of the case: the side a few mm off the seam from which (almost) every ray meets the case
            for w_, P2, k_ in ((wA, A, ka), (wB, B, kb)):
                c_ = P_.mean(0)
                t2 = thick_axis(P2, c_ - 0.8 * nAB if P2 == A else c_ + 0.8 * nAB)
                th_ = t2[1] if t2 else 4.0
                q_in = c_ + (th_ + 6.0) * w_ - 3.0 * nAB * (1 if P2 == A else -1)
                q_out = c_ - (th_ + 6.0) * w_ - 3.0 * nAB * (1 if P2 == A else -1)
                s_in, s_out = enclosed(q_in), enclosed(q_out)
                if os.environ.get('TPM_FAST_DEBUG'):
                    print('    side', P2, q_in.round(1), q_out.round(1), s_in, s_out, seen(q_in), seen(q_out), flush=True)
                v_in, v_out = seen(q_in), seen(q_out)
                if (v_in and not v_out) or (v_in == v_out and s_out > s_in):      # rev. 0.16i: out of sight first
                    w_[k_] = -w_[k_]
            kn = int(np.argmax(np.abs(nAB)))
            ks = [k for k in range(3) if k not in (ka, kn)]
            if ka == kb:
                ks = [k for k in range(3) if k not in (ka, kn)]
            else:
                ks = [k for k in range(3) if k not in (ka, kb)]
            if not ks:
                fails.append(dict(a=A, b=B, fastener='seam plate', note='направление шва не найдено')); continue
            kv = ks[0]
            v = np.zeros(3); v[kv] = 1.0
            lo_, hi_ = P_[:, kv].min(), P_[:, kv].max()
            Ls = hi_ - lo_
            spots = [0.5] if Ls < 70 else [0.2, 0.8]
            made = 0
            for fr in spots:
                for shift in (0.0, 8.0, -8.0, 16.0, -16.0, 24.0, -24.0):
                    tpos = lo_ + fr * Ls + shift
                    if not (lo_ + 7 <= tpos <= hi_ - 7):
                        WHY.append('S-short'); continue
                    x = P_.mean(0).copy(); x[kv] = tpos
                    H = 6.0
                    if ka == kb:
                        u = np.zeros(3); u[kn] = 1.0
                        fa = inner_face(A, x - 3.0 * u * np.sign(nAB[kn]), wA)
                        fb = inner_face(B, x + 3.0 * u * np.sign(nAB[kn]), wA)
                        if fa is None or fb is None or abs((fa - fb) @ wA) > 0.3:
                            WHY.append('S-face'); continue
                        o = x.copy(); o[ka] = fa[ka]; o = o - 13.0 * u
                        sA, sB = (A, o + 6.0 * u), (B, o + 20.0 * u)
                        if np.sign(nAB[kn]) < 0:
                            sA, sB = (B, o + 6.0 * u), (A, o + 20.0 * u)
                        bosses = [(P2, ['col', (pt_ - 0.5 * wA).tolist(), (pt_ + H * wA).tolist(), 3.4]) for P2, pt_ in (sA, sB)]
                        mesh = slab(o + (H + 0.02) * wA, u, v, wA, 26.0, 12.0, 3.0)
                        heads = [(pt_ + (H + 0.02) * wA, -wA, P2) for P2, pt_ in (sA, sB)]
                    else:
                        fa = inner_face(A, x - 2.0 * nAB, wA)
                        fb = inner_face(B, x + 2.0 * nAB, wB)
                        if fa is None or fb is None:
                            WHY.append('S-face2'); continue
                        o = x.copy(); o[ka] = fa[ka]; o[kb] = fb[kb]
                        cA, cB = o + 15.0 * wB, o + 15.0 * wA       # the two heads clear of each other
                        bosses = [(A, ['col', (cA - 0.5 * wA).tolist(), (cA + H * wA).tolist(), 3.4]),
                                  (B, ['col', (cB - 0.5 * wB).tolist(), (cB + H * wB).tolist(), 3.4])]
                        corner_ = o + (H + 0.02) * wA + (H + 0.02) * wB
                        mesh = slab(corner_ - 0.0 * wB, wB, v, wA, 19.0, 12.0, 3.0) + slab(corner_, wA, v, wB, 19.0, 12.0, 3.0)
                        heads = [(cA + (H + 0.02) * wA, -wA, A), (cB + (H + 0.02) * wB, -wB, B)]
                    if not free(mesh, 'fixed', {A, B}):
                        WHY.append('S-plate'); continue
                    ok_b = True
                    for P2, sp in bosses:
                        em = ear_mesh(sp)
                        bm = em - by[P2].mesh
                        if (em ^ by[P2].mesh).volume() < 3.0 or not free(bm, 'fixed', {P2}) or (bm ^ mesh).volume() > 1e-3:
                            ok_b = False; break
                    if not ok_b:
                        WHY.append('S-boss'); continue
                    name = f'case seam plate {max([int(pl["name"].split()[-1]) for pl in plates] + [0]) + 1:03d}'
                    plate_part(name, mesh)
                    saved = {P2: by[P2].mesh for P2, _ in bosses}
                    for P2, sp in bosses:
                        by[P2].mesh = by[P2].mesh + ear_mesh(sp); TM.pop(P2, None)
                    got = []
                    try:
                        for h, d_, P2 in heads:
                            f_ = try_screw(name, P2, h, d_, 'M3', ['insert'])
                            if f_ is None:
                                break
                            f_['a'], f_['b'] = name, P2
                            f_['ears'] = f_.get('ears', []) + [[P2, sp] for P3, sp in bosses if P3 == P2]
                            got.append(f_)
                    finally:
                        for P2, m0 in saved.items():
                            by[P2].mesh = m0; TM.pop(P2, None)
                    if len(got) < 2:
                        WHY.append('S-screw')
                        del by[name]; del bbs[name]; TM.pop(name, None)
                        continue
                    pinfo = dict(name=name, a=A, b=B, kind='strip' if ka == kb else 'angle', mesh=[list(map(list, geo.to_arrays(mesh)[0])), geo.to_arrays(mesh)[1].tolist()],
                                 w=wA.tolist())
                    plates.append(pinfo)
                    taken.append(mesh)
                    put(got)
                    made += 1
                    break
            if not made:
                # no plate: a screw straight from the inside, through one panel (a lip, a deck from below) into the other
                got_ = fasten(A, B, 'M3', ['insert', 'pt'], j.get('gap') or 0.0) or fasten(A, B, 'M2', ['pt'], j.get('gap') or 0.0)
                if got_:
                    for g_ in got_:
                        g_.pop('_c', None)
                    put(got_)
                    join(A, B)
                    print(f'  {A} | {B}: seam direct ' + ', '.join(f"{g['type']} {g['size']}x{g['L']}" for g in got_), flush=True)
                    WHY.clear(); BLK.clear()
                    continue
            if made:
                join(A, B)
                print(f'  {A} | {B}: seam ' + ('strip' if ka == kb else 'angle') + f' x{made}', flush=True)
            else:
                fails.append(dict(a=A, b=B, fastener='seam plate', note=j.get('note', '')))
                print(f'  no room: {A} | {B} | seam', dict(__import__('collections').Counter(WHY)), __import__('collections').Counter(BLK).most_common(4), flush=True)
            WHY.clear(); BLK.clear()

    # the base plate's screws (feet.py) and the profiles' M5 under the tiles: point by point (rev. 0.18e)
    base_sync(res, set(by))
    seen_ = set()
    for e in list(res):
        k_ = json.dumps([e['type'], e['a'], e['b'], [round(x, 3) for x in e['p']]])
        if k_ in seen_:
            res.remove(e)
        seen_.add(k_)
    step(None)
    # a joint that found no room but whose parts became one body through fasteners set after it needs none of its own
    for r in list(fails):
        if r.get('fastener') != 'corner bracket' and r['a'] in by and r['b'] in by and root(r['a']) == root(r['b']):
            fails.remove(r)
            redundant.append(dict(a=r['a'], b=r['b'], fastener=r.get('fastener')))
    if ONLY:
        return
    pocket_sync(res, by)
    save(dict(note='tools/model/fasteners.py: крепёж машинки (ред. 0.16b)', fasteners=res, fails=fails, redundant=redundant, pressed=pressfit, plates=plates))
    from collections import Counter
    print(f'{DATA}: {len(res)} fasteners', Counter(g['type'] + ' ' + g['size'] for g in res), f'; joints with no room: {len(fails)}; already one body: {len(redundant)}')


def block_screws(F):
    """rev. 0.24: every type block is held by two M2 screws for plastics, one at either end, through the ring's rims into its
    end faces (it was one: with play in the socket its other end was free). In the rims the screws pass through slots
    0.6 mm longer than wide along the line: the block is set first, then clamped. The places were tried over 291 states of
    the machine (the shuttle's positions and rows, the unit's slide, the ribbon, the carriage): 0.45 mm free all round."""
    import params as P, typeblocks as TB
    old = [e for e in F if e['a'] == 'font ring' and e['b'].startswith('type block ')]
    zlo, zhi = min(e['p'][2] for e in old), max(e['p'][2] for e in old)
    new = {}
    for m in range(P.NPOS):
        xc = (P.BLOCK_U0 + P.BLOCK_U1) * P.U / 2; w = math.radians(TB.home_angle(m)); c, s = math.cos(w), math.sin(w)
        yc = math.sqrt(56.5 ** 2 - xc ** 2)
        x, y = c * xc - s * yc, P.AXIS_Y + s * xc + c * yc
        for z, d, tA in ((zlo, 1.0, 3.0), (zhi, -1.0, 2.0)):
            at = lambda q, k=0.0: [round(x + k * c, 4), round(y + k * s, 4), round(q, 4)]
            ears = [['font ring', 'col', at(z), at(z + d * (tA - 0.02)), 2.0]] + \
                [['font ring', 'cut', at(z - d * 0.5, k), at(z + d * (tA + 0.01), k), 1.1] for k in (-0.3, -0.15, 0.0, 0.15, 0.3)]
            new[m, d] = dict(type='pt', size='M2', p=at(z), d=[0.0, 0.0, d], L=6, tA=tA, ears=ears, csk=False, a='font ring', b=f'type block {m}')
    for e in old:                                    # the numbers of the fasteners stay: the new ones come last
        e.update(new.pop((int(e['b'].split()[-1]), e['d'][2])))
    F.extend(new[k] for k in sorted(new))
    return len(new)


if __name__ == '__main__':
    if sys.argv[1:] == ['--blocks']:
        sys.path.insert(0, os.path.join(HERE, '..')); import paths  # noqa: F401
        D_ = load()
        n_ = block_screws(D_['fasteners'])
        save(D_)
        print(f'{DATA}: second screws of the type blocks added {n_}')
        sys.exit(0)
    if sys.argv[1:] == ['--base']:                   # rev. 0.25: the base's own screws after a change of its tiles, no new plan
        D_ = load()
        n_ = base_sync(D_['fasteners']); save(D_)
        print(f'{DATA}: the base: {n_[0]} added, {n_[1]} dropped;', base_check(D_['fasteners']) or 'every hole has its screw')
        sys.exit(0)
    if sys.argv[1:] == ['--manual']:
        # rev. 0.18e: the hand-made entries (MANUAL) of joints the plan has no fastener for yet, added without a new plan
        D_ = load()
        have = {frozenset((e['a'], e['b'])) for e in D_['fasteners']}
        n_ = 0
        for (a_, b_), es in {**MANUAL, **_plate_screws()}.items():
            if frozenset((a_, b_)) not in have:
                D_['fasteners'] += [dict(e, ears=[[x[0], *x[1]] if len(x) == 2 else list(x) for x in e.get('ears', [])]) for e in es]; n_ += len(es)
        import trimesh as _T
        names_ = {pl['name'] for pl in D_['plates']}
        for pl in MANUAL_PLATES:
            if pl['name'] in names_:
                continue
            x0, x1, y0, y1, z0, z1 = pl['box']
            bx = _T.creation.box(extents=[x1 - x0, y1 - y0, z1 - z0])
            bx.apply_translation([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2])
            D_['plates'].append(dict(name=pl['name'], a=pl['a'], b=pl['b'], kind=pl['kind'],
                                     mesh=[bx.vertices.tolist(), bx.faces.tolist()], w=pl['w']))
            D_['fasteners'] += [dict(e) for e in pl['screws']]; n_ += len(pl['screws'])
        save(D_)
        print(f'{DATA}: manual entries added {n_}')
        sys.exit(0)
    if sys.argv[1:] == ['--pockets']:
        # rev. 0.18f: only the depths of the inserts' pockets (no new plan)
        sys.path.insert(0, os.path.join(HERE, '..')); import paths  # noqa: F401
        import parts as PT_
        D_ = load()
        r_ = pocket_sync(D_['fasteners'], {p.name: p for p in PT_.build(PT_.State())})
        save(D_)
        for x in r_:
            if x[3]:
                print('  ', *x)
        print(f'{DATA}: pockets deeper than their insert {len(r_)}, through {sum(x[3] == "through" for x in r_)}, thin {sum(x[3] == "thin" for x in r_)}')
        sys.exit(0)
    if sys.argv[1:] == ['--base']:
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        # rev. 0.18e: only the base's screws brought in line with data/feet.json and the tiles (no new plan)
        D_ = load()
        a_, d_ = base_sync(D_['fasteners'])
        save(D_)
        print(f'{DATA}: base screws added {a_}, dropped {d_}; check:', base_check(D_['fasteners']) or 'ok')
    else:
        plan()
