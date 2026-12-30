"""rev. 0.16: the change of the font ring, checked against the model.

The font set is the font ring with its eleven type blocks and eleven code combs (parts.font_ring_mesh). To change it:
  1. the shuttle at rest (row -1, position 5), the carriage anywhere on the line;
  2. the reading arm's nut off (a hexagon spacer, its top over the cords' frame), the arm up 16.5 mm off its dowel, on
     its pin all the way, turned 90 deg toward the typist and let down 1.5 mm onto its rest (reader.swing_tf): the head
     is out of the ring and stays there by itself;
  3. the ring's two knurled screws out (their heads on the tabs at the ring's ends, from above);
  4. the ring up 4 mm off its dowels, 3 mm toward the typist (off the ribbon), up to 90 mm, then 10 mm to the right and
     to 10 mm toward the typist (rev. 0.18: the line space rack, longer for 2 lines, stands over the ring's left end
     with the carriage at the line's start), and up out of the machine.
Back in the reverse order; nothing is set again (the dowels place the ring, the arm's dowel places the head).
This script sweeps the motions in small steps against every other part of the model, at the carriage's start, middle
and end; rev. 0.18h: the post, the pin and the dowel are obstacles too, the head is swung at all three places of the
carriage, the nut and the screws are taken out as well, there must be room for the fingers round the nut, the arm must
stay on its pin and end on its rest, and the least distances are written down. The other font sets go the same way:
their blocks and combs stay inside the ring's own reach (sets_reach). It writes gen/model/ringswap.json; it also
renders the change (gen/model/renders/ring_change.png).
Usage: python3 -I ringswap.py OUT_DIR"""
import os, sys, json, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402 rev. 0.16b: all tools/ folders
import numpy as np
import params as P
import parts as PT
import reader as RD
import geo

HEAD = ('reading head', 'feeler', 'print point indicator', 'reading stem', 'reading retract', 'reading arm nut',
        'reading cord', 'read pulley', 'read cord', 'read sheath stop')      # rev. 0.17a: the cords, their pulleys, frame and stops ride it
UNIT = ('font ring', 'type block', 'code comb', 'comb pin')       # 'font ring dowels' / 'screws' / 'inserts' stay
OFF, FIRST, UP1, TOWARD, UP2 = 4.0, 3.0, 90.0, 10.0, 120.0
RIGHT = 10.0                    # rev. 0.18: 6; rev. 0.18h
FINGERS = 9.0                   # mm of free room round the top of the nut (a fingertip from the side)


def ring_path():
    pts = [(0.0, 0.0, 2.0), (0.0, 0.0, OFF)]
    pts += [(0.0, -y, OFF + y) for y in np.arange(1.0, FIRST + 0.1, 1.0)]
    pts += [(0.0, -FIRST, z) for z in np.arange(OFF + FIRST + 2.0, UP1 + 0.1, 3.0)]
    pts += [(RIGHT * t, -FIRST - (TOWARD - FIRST) * t, UP1) for t in (0.25, 0.5, 0.75, 1.0)]
    pts += [(RIGHT, -TOWARD, UP1 + z) for z in np.arange(4.0, UP2 + 0.1, 4.0)]
    return pts


def gap(M, others, least, L=3.0):
    """the least distance of M to the others, kept in the dict least by the part's name"""
    bb = M.bounding_box()
    for p in others:
        b = p.mesh.bounding_box()
        if p.mesh.is_empty() or any(bb[i] > b[i + 3] + L or b[i] > bb[i + 3] + L for i in range(3)):
            continue
        g = float(M.min_gap(p.mesh, L))
        if g < L and g < least.get(p.name, L):
            least[p.name] = round(g, 2)


def sets_reach():
    """rev. 0.18h: how far the blocks (out) and the combs (in) of every font set reach from the shuttle's axis, mm"""
    import glob
    out = {}
    for f in sorted(glob.glob(os.path.join(paths.GEN, 'fonts', '*', 'web.json'))):
        w = json.load(open(f)); raw = open(f[:-4] + 'bin', 'rb').read()
        r_out, r_in, z0, z1 = 0.0, 1e9, 1e9, -1e9
        for p in w['parts']:
            if not p['n'].startswith(('type block', 'code comb')):
                continue
            off, nv = w['geoms'][p['geo']][:2]
            V = np.frombuffer(raw, '<i2', nv * 3, off).reshape(-1, 3) * w['Q'] + np.asarray(p['o'])
            r = np.hypot(V[:, 0], V[:, 1] - P.AXIS_Y)
            r_out = max(r_out, float(r.max())); r_in = min(r_in, float(r.min()))
            z0 = min(z0, float(V[:, 2].min())); z1 = max(z1, float(V[:, 2].max()))
        out[os.path.basename(os.path.dirname(f))] = [round(v, 2) for v in (r_out, r_in, z0, z1)]
    return out


def hits(M, others):
    out = []
    bb = M.bounding_box()
    for p in others:
        b = p.mesh.bounding_box()
        if any(bb[i] > b[i + 3] or b[i] > bb[i + 3] for i in range(3)):
            continue
        v = (M ^ p.mesh).volume()
        if v > 0.01:
            out.append((p.name, round(v, 2)))
    return out


def _own_fasteners():
    """rev. 0.16g: the fasteners that hold the ring's own parts together (the type blocks' M2 setting screws in the
    ring's rim): they leave with the ring. Before, the check left them in the machine and found the ring's way
    'blocked' by its own screws (from 0.16b, when the fasteners came into the model, to 0.16f)."""
    import fasteners as FA
    F = FA.load() or {}
    own = set()
    for i, e in enumerate(F.get('fasteners', [])):
        if _unit_part(e['a']) and _unit_part(e['b']):
            own.add(f'{i + 1:04d}')
    return own


def _unit_part(n):
    return n.startswith(UNIT) and not n.startswith(('font ring dowels', 'font ring screws', 'font ring inserts'))


_OWN = None
_HEADF = None


def is_head(n):
    """rev. 0.18: the head's parts and the fasteners that hold them together (the cords' frame on the arm: its M3 screws
    and inserts turned with the head, the check left them in place and found the head 'blocked' by them)"""
    global _HEADF
    if n.startswith(HEAD):
        return True
    if n.split()[0] in ('screw', 'insert', 'nut', 'grub', 'washer'):
        if _HEADF is None:
            import fasteners as FA
            F = FA.load() or {}
            _HEADF = {f'{i + 1:04d}' for i, e in enumerate(F.get('fasteners', [])) if e['a'].startswith(HEAD) and e['b'].startswith(HEAD)}
        return n.split()[-1].split('/')[0] in _HEADF
    return False


def is_unit(n):
    global _OWN
    if _unit_part(n):
        return True
    if n.split()[0] in ('screw', 'insert', 'nut', 'T-nut', 'grub', 'washer'):
        if _OWN is None:
            _OWN = _own_fasteners()
        return n.split()[-1].split('/')[0] in _OWN
    return False


def run():
    res = dict(swing=[], ring={}, nut=[], screws=[], rest={}, least={},
               steps=dict(off=OFF, first=FIRST, up1=UP1, toward=TOWARD, up2=UP2, right=RIGHT, swing_up=RD.SWING_OVER,
                          rest=RD.SWING_UP, swing_deg=RD.SWING_DEG))
    cars = (P.CAR_X_START, 0.5 * (P.CAR_X_START + P.CAR_X_END), P.CAR_X_END)
    lh, lr, ln, ls = {}, {}, {}, {}
    nut = lambda n: n == 'reading arm nut'
    for car in cars:
        # the nut: turned off its thread, up over the pin and out; the fingers round its top
        ps = PT.build(PT.State(car=float(car)))
        N = next(p.mesh for p in ps if nut(p.name))
        others = [p for p in ps if not nut(p.name)]
        for z in np.arange(0.0, 60.1, 2.0):
            res['nut'] += [dict(car=float(car), z=float(z), hits=h) for h in [hits(N.translate((0, 0, z)), others)] if h]
        top = N.bounding_box()[5]
        F = geo.zcyl(*RD.PIVOT, top - 10.0, top, RD.ARM_NUT_R + FINGERS, 32)
        gap(F, others, ln)
        res['nut'] += [dict(car=float(car), fingers=h) for h in [hits(F, others)] if h]
        # the head's swing (the ring still in place)
        for f in np.linspace(0.05, 1.0, 20):
            ps = PT.build(PT.State(car=float(car), head_swing=float(f)))
            H = geo.union([p.mesh for p in ps if is_head(p.name) and not nut(p.name)])
            others = [p for p in ps if not is_head(p.name)]
            h = hits(H, others)
            if h:
                res['swing'].append(dict(car=float(car), f=round(float(f), 3), hits=h))
            gap(H, [p for p in others if p.name not in ('reading arm pin', 'reading arm dowel', 'reading arm rest') and
                    not p.name.startswith(('sheath read', 'wire cord in read'))], lh)
        # the ring's way out, the head on its rest
        U = geo.union([p.mesh for p in ps if is_unit(p.name)])
        others = [p for p in ps if not is_unit(p.name) and p.name != 'font ring screws']      # step 3: out
        for s in next(p.mesh for p in ps if p.name == 'font ring screws').decompose():
            o = [p for p in ps if p.name != 'font ring screws']
            way = [(0.0, 0.0, z) for z in np.arange(14.0, 26.1, 3.0)] + [(0.0, -y, 26.0) for y in np.arange(3.0, 60.1, 3.0)]
            for t in way:                                                       # off its thread, up, and out to the typist
                res['screws'] += [dict(car=float(car), t=[float(x) for x in t], hits=h) for h in [hits(s.translate(t), o)] if h]
                gap(s.translate(t), o, ls)
        bad = []
        for t in ring_path():
            h = hits(U.translate(t), others)
            if h:
                bad.append(dict(t=[round(float(x), 1) for x in t], hits=h))
            if t[1] <= -2.0:
                gap(U.translate(t), others, lr)
        res['ring'][f'{car:.0f}'] = bad
    arm, rest = (next(p.mesh for p in ps if p.name == n) for n in ('reading stem and arm', 'reading arm rest'))
    res['rest'] = dict(gap=round(float(arm.min_gap(rest, 5.0)), 3), on_pin=round(RD.ARM_PIN_Z[1] - RD.ARM_Z[0] - RD.SWING_OVER, 2))
    srt = lambda d: dict(sorted(d.items(), key=lambda kv: kv[1])[:5])
    res['least'] = dict(head=srt(lh), ring=srt(lr), nut_fingers=srt(ln), screws=srt(ls))
    S = sets_reach()
    base = S.get('alcarin')
    res['sets'] = dict(n=len(S), beyond={k: v for k, v in S.items() if base and
                       (v[0] > base[0] + 0.5 or v[1] < base[1] - 0.5 or v[2] < base[2] - 0.5 or v[3] > base[3] + 0.5)}, alcarin=base)
    res['ok'] = not (res['swing'] or res['nut'] or res['screws'] or any(res['ring'].values()) or res['sets']['beyond']) \
        and res['rest']['gap'] < 0.05 and res['rest']['on_pin'] >= 4.0
    return res


def render_change(out_dir):
    import render
    ps0 = PT.build(PT.State(head_swing=1.0))
    keep = [p for p in ps0 if p.group != 'case' and not p.name.startswith(('paper', 'font ring screws', 'reading arm nut'))]
    moved = []
    for p in keep:
        if is_unit(p.name):
            import dataclasses
            moved.append(dataclasses.replace(p, mesh=p.mesh.translate((RIGHT, -TOWARD, UP1 + UP2))))
        else:
            moved.append(p)
    sel = [p for p in moved if p.group in ('shuttle', 'reader', 'uframe', 'carriage', 'hammer') or p.name.startswith(('shaft', 'guide rod'))]
    objs = []
    for i, p in enumerate(sel):
        V, F = geo.to_arrays(p.mesh)
        objs.append((V, F, p.color, i))
    img, _ = render.render(objs, ((-360, -560, 620), (10, -50, 300)), W=1700, H=1800)
    os.makedirs(os.path.join(out_dir, 'renders'), exist_ok=True)
    img.save(os.path.join(out_dir, 'renders', 'ring_change.png'))


if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else paths.MODEL
    r = run()
    json.dump(r, open(os.path.join(out, 'ringswap.json'), 'w'), ensure_ascii=False, indent=1)
    f = lambda x: f"{x:.0f}"
    open(paths.tex('ringswap_num.tex'), 'w').write(
        f"\\newcommand\\rsup{{{f(UP1)}}}\n\\newcommand\\rstoward{{{f(TOWARD)}}}\n\\newcommand\\rsuptwo{{{f(UP2)}}}\n"
        f"\\newcommand\\rsright{{{f(RIGHT)}}}\n\\newcommand\\rsswup{{{f'{RD.SWING_OVER:.1f}'.replace('.', '{,}')}}}\n\\newcommand\\rsswdeg{{{f(RD.SWING_DEG)}}}\n"
        f"\\newcommand\\rsfirst{{{f(FIRST)}}}\n\\newcommand\\rsset{{{f'{RD.SWING_OVER - RD.SWING_UP:.1f}'.replace('.', '{,}')}}}\n"
        f"\\newcommand\\rsok{{{'свободен' if r['ok'] else 'НЕ свободен'}}}\n")
    print('ring change ok' if r['ok'] else 'ring change BLOCKED', json.dumps({k: v for k, v in r.items() if k != 'steps'}, ensure_ascii=False)[:3000])
    try:
        render_change(out)
    except Exception as e:                        # the picture is a convenience; the check is the json
        print('render:', e)
    sys.exit(0 if r['ok'] else 1)          # rev. 0.18h: the build stops (it only wrote it in the document)
