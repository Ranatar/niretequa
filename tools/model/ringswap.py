"""rev. 0.16: the change of the font ring, checked against the model.

The font set is the font ring with its eleven type blocks and eleven code combs (parts.font_ring_mesh). To change it:
  1. the shuttle at rest (row -1, position 5), the carriage anywhere on the line;
  2. the reading arm's knurled nut off, the arm up 15 mm off its dowel and turned 90 deg about its pin toward the
     typist (reader.swing_tf): the head leaves the ring;
  3. the ring's two knurled screws out (their heads on the tabs at the ring's ends, from above);
  4. the ring up 90 mm off its dowels, 8 mm toward the typist and 6 mm to the right (rev. 0.18: the line space rack,
     longer for 2 lines, stands over the ring's left end with the carriage at the line's start), and up out of the
     machine.
Back in the reverse order; nothing is set again (the dowels place the ring, the arm's dowel places the head).
This script sweeps both motions in small steps against every other part of the model, at the carriage's start, middle
and end, and writes gen/model/ringswap.json; it also renders the change (gen/model/renders/ring_change.png).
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
UP1, TOWARD, UP2 = 90.0, 8.0, 120.0
RIGHT = 6.0                     # rev. 0.18


def ring_path():
    pts = [(0.0, 0.0, z) for z in np.arange(2.0, UP1 + 0.1, 4.0)]
    pts += [(RIGHT * y / TOWARD, -y, UP1) for y in np.arange(2.0, TOWARD + 0.1, 2.0)]
    pts += [(RIGHT, -TOWARD, UP1 + z) for z in np.arange(5.0, UP2 + 0.1, 5.0)]
    return pts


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
    res = dict(swing=[], ring={}, steps=dict(up1=UP1, toward=TOWARD, up2=UP2, swing_up=RD.SWING_UP, swing_deg=RD.SWING_DEG))
    # the head's swing (the ring still in place)
    for f in np.linspace(0.05, 1.0, 20):
        ps = PT.build(PT.State(head_swing=float(f)))
        H = geo.union([p.mesh for p in ps if is_head(p.name)])
        others = [p for p in ps if not is_head(p.name) and p.name not in ('reading post', 'reading arm pin', 'reading arm dowel')]
        h = hits(H, others)
        if h:
            res['swing'].append(dict(f=round(float(f), 3), hits=h))
    # the ring's way out, the head swung, at the carriage's start, middle and end
    for car in (P.CAR_X_START, 0.5 * (P.CAR_X_START + P.CAR_X_END), P.CAR_X_END):
        ps = PT.build(PT.State(car=float(car), head_swing=1.0))
        U = geo.union([p.mesh for p in ps if is_unit(p.name)])
        others = [p for p in ps if not is_unit(p.name) and p.name != 'font ring screws']      # step 3: out
        bad = []
        for t in ring_path():
            h = hits(U.translate(t), others)
            if h:
                bad.append(dict(t=[round(x, 1) for x in t], hits=h))
        res['ring'][f'{car:.0f}'] = bad
    res['ok'] = not res['swing'] and not any(res['ring'].values())
    return res


def render_change(out_dir):
    import render
    ps0 = PT.build(PT.State(head_swing=1.0))
    keep = [p for p in ps0 if p.group != 'case' and not p.name.startswith(('paper', 'font ring screws'))]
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
        f"\\newcommand\\rsright{{{f(RIGHT)}}}\n\\newcommand\\rsswup{{{f(RD.SWING_UP)}}}\n\\newcommand\\rsswdeg{{{f(RD.SWING_DEG)}}}\n"
        f"\\newcommand\\rsok{{{'свободен' if r['ok'] else 'НЕ свободен'}}}\n")
    print('ring change ok' if r['ok'] else 'ring change BLOCKED', json.dumps({k: v for k, v in r.items() if k != 'steps'}, ensure_ascii=False)[:1500])
    try:
        render_change(out)
    except Exception as e:                        # the picture is a convenience; the check is the json
        print('render:', e)
