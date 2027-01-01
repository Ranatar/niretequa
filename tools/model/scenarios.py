"""Motion scenarios for interference checks."""
import numpy as np
import rcache as RC          # rev. 0.18d: content-addressed results (tools/rcache.py)
import params as P
import parts as PT
import data as D
import checks, memtrim as MT

def key_frames(k, tier):
    """Bail travels produced by a full press of key k in the given tier."""
    fr = {}
    for bail, t, gap in PT.plate_lugs(k):
        if t == tier:
            fr[bail] = max(fr.get(bail, 0.0), P.TP - gap)
    return fr


def check_moving(state, movers, others_filter=None):
    """Interference of parts whose mov matches movers against everything else."""
    MT.trim(3000)                                  # rev. 0.27: the states' meshes let go in time
    ps = PT.build(state)
    mov = [p for p in ps if any(p.mov.startswith(m) for m in movers)]
    rest = [p for p in ps if p not in mov]
    res = []
    bb_m = checks.bboxes(mov); bb_r = checks.bboxes(rest)
    # movers of different motion groups against each other (e.g. the lifting shuttle and the turning detent wheel)
    for i, a in enumerate(mov):
        for j in range(i + 1, len(mov)):
            b = mov[j]
            if checks.allowed(a.name, b.name):         # rev. 0.18g: a group's parts among themselves too (the levers of 'wtree')
                continue
            if np.all(bb_m[j, :3] < bb_m[i, 3:] - 0.05) and np.all(bb_m[j, 3:] > bb_m[i, :3] + 0.05):
                v = RC.pair_volume(a.mesh, b.mesh)     # rev. 0.18d: kept by the meshes' keys
                if v > 0.05:
                    res.append((a.name, b.name, round(v, 2)))
    for i, a in enumerate(mov):
        lo, hi = bb_m[i, :3], bb_m[i, 3:]
        ov = np.all(bb_r[:, :3] < hi - 0.05, 1) & np.all(bb_r[:, 3:] > lo + 0.05, 1)
        for j in np.nonzero(ov)[0]:
            b = rest[j]
            if checks.allowed(a.name, b.name):
                continue
            v = RC.pair_volume(a.mesh, b.mesh)     # rev. 0.18d: kept by the meshes' keys
            if v > 0.05:
                res.append((a.name, b.name, round(v, 2)))
    return res


def cycle_state(a, pos_t, row_t, **kw):
    """Machine state at cycle angle a for a target position/row (the shuttle starts at home)."""
    k = PT.cam_lift('out', a)
    home_p = (P.NPOS - 1) / 2
    bits = tuple(b for b, v in (('r1', 1), ('r2', 2), ('r4', 4), ('r8', 8)) if int(pos_t) & v) + \
        tuple(b for b, v in (('l1', 1), ('l2', 2), ('l4', 4)) if int(row_t) & v)
    # rev. 0.10: the feelers go out while the read cam is low and stop on the tabs of the target cell; the W latch
    # holds the escapement rods from the reading to 345 deg, the sectors hold B and C
    import reader as RD
    v = RD.cell_code(pos_t, row_t)
    feel, fr = {}, {}
    if kw.get('lock_read'):            # rev. 0.11: dead marks and spaces: the read lock keeps the feelers in
        v = None
    if v is not None and 'feel' not in kw:
        feel, fr = RD.read_state(v, 1.0 - PT.cam_lift('read', a))
        if P.CYCLE['read'][0] <= a <= P.CYCLE['wlatch']:
            fr['Wr'] = P.READ_K * v[0]
        kw = dict(kw, feel=feel, frames=dict(kw.get('frames', {}), **fr))
    if 'u_in' not in kw:               # rev. 0.11: U's finger goes into the teeth for the release; rev. 0.14: from 190 deg
        kw = dict(kw, u_in=P.CYCLE['u_in'][0] <= a <= P.CYCLE['u_in'][1])
    if 'm_reset' not in kw:            # rev. 0.17: the switches' cams (escR lifts M's sector, escD draws the dog out)
        kw = dict(kw, m_reset=PT.cam_lift('escR', a))
    if 'dog_out' not in kw:
        kw = dict(kw, dog_out=PT.cam_lift('escD', a))
    return PT.State(pos=home_p + (pos_t - home_p) * k, row=P.REST_ROW + (row_t - P.REST_ROW) * k, cycle=a, bits=bits,
                    detent=PT.cam_lift('detent', a), hammer=0.0 if kw.get('lock_hammer') else PT.cam_lift('strike', a),
                    cock=PT.cam_lift('cock', a),
                    lock=PT.cam_lift('lock', a), **kw)


def escape_states():
    """rev. 0.9c: the escapement: U set for every width with and without +-u, the finger in; backspace and back-a-letter
    at the ends and the middle of the line; the memory arm at every width."""
    import math, escape as E
    T = 5.053 * math.radians(6.0)
    out = []
    for n in (0, 60, 300):                        # carriage at the start, the middle, near the end (units)
        car0 = P.CAR_X_START - n * T
        for w in range(4, 17, 2):
            for pm in (-1, 0, 1):
                out.append((PT.State(car=car0, frames={'W': float(w - 4)}, u_in=True, pm_u=pm), f'U w={w} pm={pm} car {n}u'))
        for mem in (0, 4, 10, 17):
            out.append((PT.State(car=car0, esc_mem=mem), f'M mem={mem} car {n}u'))
            # rev. 0.17: M coupled (the wedge in, the sector down) and let go (the sector up)
            out.append((PT.State(car=car0, esc_mem=mem, u_in=True), f'M in mem={mem} car {n}u'))
            out.append((PT.State(car=car0, esc_mem=mem, m_reset=1.0), f'M reset mem={mem} car {n}u'))
            if n > 20:
                for f in (0.05, 0.1, 0.3, 1.0):
                    st_ = PT.State(pressed={47: f}, esc_mem=mem)
                    b = E.b_angle(st_)
                    out.append((PT.State(car=car0 + 5.053 * math.radians(max(0.0, b - E.B_CATCH)), pressed={47: f}, esc_mem=mem),
                                f'back mem={mem} at {f} car {n}u'))
        if n > 0:
            for f in (0.1, 0.5, 1.0):
                b = E.BKSP_DEG * f
                out.append((PT.State(car=car0 + 5.053 * math.radians(max(0.0, b - E.B_CATCH)), pressed={46: f}), f'bksp at {f} car {n}u'))
        # rev. 0.11: carriage release: the dog out, the carriage moved by hand between whole teeth of the wheel
        for f, dn in ((0.5, 0.0), (1.0, 0.0), (1.0, -0.37), (1.0, -0.5)):     # (the left margin stop is at the start)
            out.append((PT.State(car=car0 + dn * T, car_release=f), f'release {f} car {n}{dn:+.2f}u'))
    return out


def run(verbose=True, progress=None):
    def states(label, values, describe=str):
        return progress.track(label, values, describe=describe) if progress else values

    def finished(label, rows):
        if progress:
            progress.note(f'{label} · найдено пересечений {len(rows)}')
            for tag, a, b, volume in rows[:3]:
                progress.note(f'  {tag} · {a} / {b} · пересечение {volume:.3f} мм³')

    report = {}
    out = []
    shuttle = [(pos, row) for row in (P.REST_ROW, -0.5, 0, 1, 2, 3, 3.5, 4, 5, 6, 7)
               for pos in np.arange(0, 10.01, 0.5)]
    for pos, row in states("Ход и поворот челнока", shuttle,
                           lambda pair: f"позиция {pair[0]:g}, ряд {pair[1]:g}"):
        st = PT.State(pos=float(pos), row=row)
        for r in check_moving(st, ['shuttle', 'drum', 'tape', 'lift', 'collar', 'ribbon', 'wtree']):
            out.append((f'pos {pos:.1f} row {row}',) + r)
    report['shuttle'] = out
    finished("Ход и поворот челнока", out)
    out = []
    slides = [(su, pos, row, hm) for su in (0, 9, 17) for pos in (0, 5, 10)
              for row, hm in ((P.REST_ROW, 0.0), (0, 0.0), (7, 0.0), (0, 1.0), (7, 1.0))]
    for su, pos, row, hm in states("Ход ползуна и крайние положения челнока", slides,
                                   lambda case: f"ход {case[0]}, позиция {case[1]}, ряд {case[2]}, молоток {case[3]:g}"):
        st = PT.State(pos=pos, slide_u=su, row=row, hammer=hm)
        for r in check_moving(st, ['uframe', 'shuttle', 'drum', 'tape', 'lift', 'collar', 'hammer', 'detent', 'ribbon', 'wtree']):
            out.append((f'slide {su}u pos {pos} row {row} hammer {hm}',) + r)
    report['slide'] = out
    finished("Ход ползуна и крайние положения челнока", out)
    out = []
    for car in states("Движение каретки и рычага возврата", np.linspace(P.CAR_X_START, P.CAR_X_END, 9)):
        for hm in (0.0, 1.0):
            st = PT.State(car=float(car), hammer=hm, slide_u=17 if hm == 0 else 0)
            for r in check_moving(st, ['carriage', 'esc', 'hammer', 'roller', 'rocker', 'ls', 'retlever']):
                out.append((f'car {car:.0f} hammer {hm}',) + r)
    # rev. 0.27: and densely: the right end plate met the bell's finger between two of the nine places
    for car in np.arange(min(P.CAR_X_START, P.CAR_X_END), max(P.CAR_X_START, P.CAR_X_END), 1.5):
        for r in check_moving(PT.State(car=float(car)), ['carriage', 'esc', 'roller', 'ls', 'retlever', 'bell', 'mlock']):
            out.append((f'car {car:.1f}',) + r)
    # rev. 0.16: the return lever: the rack's stroke (the pinion, the pawl, the roller one line) at both ends of the line
    for car in (P.CAR_X_START, P.CAR_X_END):
        for n_ in (0.0, 1.0, 1.5, 2.0):             # rev. 0.17a: every position of the line spacing selector
            for rl in (0.02, 0.3, 0.7, 1.0):
                for r in check_moving(PT.State(car=float(car), ret_lever=rl, line_space=n_), ['roller', 'ls', 'retlever']):
                    out.append((f'return lever {rl} lines {n_:g} car {car:.0f}',) + r)
    report['carriage'] = out
    finished("Движение каретки и рычага возврата", out)
    out = []
    for k in states("Нажатия клавиш", PT.key_list(), lambda k: k['id']):
        for tier in (0, 1):
            if k['id'] == 'shift' and not tier:
                continue                                     # rev. 0.27: the key itself brings the other tier
            fr = key_frames(k, tier)
            for lk in (0.0, 1.0):
                su = P.MARK_REF_U if 'O' in fr else 0.0          # a dead mark retracts the unit to the step of memory 0
                st = PT.State(pressed={k['n']: 1.0}, frames=fr, tier=tier, lock=lk, slide_u=su)
                for r in check_moving(st, [f"key{k['n']}", f"kspring{k['n']}", 'bail', 'sel', 'bit', 'tier', 'follow', 'lock', 'spring', 'nsel', 'orod', 'orock',
                                           'obc', 'stop', 'uframe']):
                    out.append((f"key {k['id']} tier {tier} lock {lk}",) + r)
    report['keys'] = out
    finished("Нажатия клавиш", out)
    # rev. 0.8b: dead marks against the memory steps: every remembered value, partway and at the step, with the other
    # sector at several values (the finger must pass it)
    out = []
    MOV = ['uframe', 'stop', 'nsel', 'followO', 'orod', 'orock', 'obc', 'spring', 'bail', 'follow', 'shuttle', 'drum', 'tape', 'lift',
           'collar', 'hammer', 'detent', 'ribbon', 'wtree']
    marks = [(nm, N, k, f, ko) for nm, N in (('B', 0.0), ('C', 16.0))
             for k in range(10 if nm == 'C' else 9) for f in (0.0, 0.4, 1.0)
             for ko in (0.0, 9.0 if nm == 'B' else 8.0)]
    for nm, N, k, f, ko in states("Набор мёртвых знаков", marks,
                                  lambda case: f"сектор {case[0]}, деление {case[2]}, доля хода {case[3]:g}"):
        other = 'C' if nm == 'B' else 'B'
        st = PT.State(slide_u=(P.MARK_REF_U + k) * f, frames={'O': 16.0 * max(f, 0.1), 'N': N * max(f, 0.1)},
                      mem={nm: float(k), other: ko})
        for r in check_moving(st, MOV):
            out.append((f'mark {nm}={k} at {f:.1f} other {ko:.0f}',) + r)
    report['marks'] = out
    finished("Набор мёртвых знаков", out)
    out = []
    for a in states("Рабочий цикл", range(0, 360, 10)):
        for pos_t, row_t in ((0, 0), (10, 7), (0, 7), (10, 0)):
            st = cycle_state(float(a), pos_t, row_t)
            for r in check_moving(st, ['cycle', 'shuttle', 'drum', 'tape', 'lift', 'collar', 'detent', 'hammer', 'ribbon', 'wtree', 'bit', 'cock', 'lock',
                                       'feel', 'slide', 'readrocker', 'followB', 'followC', 'followW', 'gov', 'train']):
                out.append((f'cycle {a} target {pos_t}/{row_t}',) + r)
    report['cycle'] = out
    finished("Рабочий цикл", out)
    # rev. 0.11: idle cycles: a dead mark (the unit retracted; rev. 0.16: it reads its zero tabs) and a space (since 0.11 its own pushers: the
    # shuttle stays at position 5 and drops to row 1 (bits r1 + r4, rev. 0.11); both locks in, the hammer held, the lip on its tail)
    out = []
    MOVI = ['cycle', 'shuttle', 'drum', 'tape', 'lift', 'collar', 'detent', 'hammer', 'ribbon', 'wtree', 'bit', 'cock', 'lock',
            'feel', 'slide', 'readrocker', 'readlock', 'hammerlock', 'uframe', 'followB', 'followC', 'followW', 'gov', 'train']      # rev. 0.18g: the governor and the train
    for a in states("Холостые циклы", range(0, 360, 10)):
        for lab, pos_t, row_t, kw in (('mark a', 6, 0, dict(slide_u=float(P.MARK_REF_U + 4), frames={'O': 16.0})),
                                      ('mark y', 10, 0, dict(slide_u=float(P.MARK_REF_U + 9), frames={'O': 16.0, 'N': 16.0})),
                                      ('space', 5, 0, dict(lock_read=1.0, lock_hammer=1.0, frames={'W': 2.0, 'R': 16.0}))):
            st = cycle_state(float(a), pos_t, row_t, **kw)
            for r in check_moving(st, MOVI):
                out.append((f'idle {lab} cycle {a}',) + r)
    report['idle'] = out
    finished("Холостые циклы", out)
    # rev. 0.10: every advancing item read at its cell: the feelers halfway and on their tabs, the receivers with them
    import reader as RD
    out = []
    for m in states("Чтение кодов литер", range(P.NPOS)):
        for r_ in range(P.NROWS):
            v = RD.cell_code(m, r_)
            if v is None:
                continue
            for f in (0.5, 1.0):
                feel, fr = RD.read_state(v, f)
                st = PT.State(pos=float(m), row=float(r_), detent=1.0, feel=feel, frames=fr,
                              mem={'B': float(v[1]) * f, 'C': float(v[2]) * f, 'H': float(v[3]) * f})
                for r in check_moving(st, ['feel', 'slide', 'followB', 'followC', 'followW', 'followH', 'hslide']):
                    out.append((f'read {m}/{r_ + 1} at {f}',) + r)
    report['read'] = out
    finished("Чтение кодов литер", out)
    # rev. 0.15: the height of the tehta -- sector H at every value with an above mark struck (the sheet let down), a mark
    # below (the finger on the zero stop), the bar's cycle reading k_bar (rev. 0.16), the reading of H, the reset, and the
    # rocker on the roller with the sheet down along the whole line
    out = []
    import heightblock as HB
    MOVH = ['followH', 'hslide', 'hcar', 'hdrv', 'hfin', 'hpawl', 'roller', 'rocker', 'rockS', 'paper', 'followO', 'orod', 'orock', 'obc', 'uframe', 'stop', 'nsel', 'bail',
            'spring', 'follow']
    k310 = next(k for k in PT.key_list() if k['id'] == 'k310')
    for kh in states("Выбор высоты техты", (0, 2, 4, 6, 8, 10)):
        for f in (0.3, 1.0):
            st = PT.State(slide_u=(P.MARK_REF_U + 4) * f, frames={'O': 16.0 * f}, mem={'H': float(kh), 'B': 4.0})
            for r in check_moving(st, MOVH):
                out.append((f'above H={kh} at {f}',) + r)
        st = PT.State(frames={'H': float(kh)}, mem={'H': float(kh)})
        for r in check_moving(st, MOVH):
            out.append((f'read H={kh}',) + r)
    for f in (0.5, 1.0):
        st = PT.State(slide_u=(P.MARK_REF_U + 9) * f, frames={'O': 16.0 * f, 'N': 16.0 * f}, mem={'H': 10.0, 'C': 9.0})
        for r in check_moving(st, MOVH):
            out.append((f'below with H=10 at {f}',) + r)
        # rev. 0.16: the bar's own cycle: the key down (frame O, the carrier pulled), feeler H reads k_bar from the bar's
        # cell and the sector turns under the finger, which follows it step by step
        import data as D_, typeblocks as TB_
        TB_.heights()
        for tier in (0, 1):
            fr = dict(key_frames(k310, tier), H=float(D_.K_BAR) * f)
            st = PT.State(pressed={k310['n']: 1.0}, frames=fr, tier=tier, slide_u=P.MARK_REF_U, mem={'H': 0.0})
            for r in check_moving(st, MOVH + [f"key{k310['n']}"]):
                out.append((f'bar read tier {tier} at {f}',) + r)
    st = PT.State(mem={'H': 10.0, 'reset': 1.0})
    for r in check_moving(st, MOVH):
        out.append(('reset',) + r)
    for car in np.linspace(P.CAR_X_START, P.CAR_X_END, 5):
        st = PT.State(car=float(car), frames={'O': 16.0}, mem={'H': 10.0}, slide_u=P.MARK_REF_U)
        for r in check_moving(st, MOVH + ['carriage', 'esc']):
            out.append((f'sheet down 10 car {car:.0f}',) + r)
    report['height'] = out
    finished("Выбор высоты техты", out)
    out = []
    for st, tag in states("Работа механизма спуска", escape_states(), lambda row: row[1]):
        for r in check_moving(st, ['esc', 'follow', 'backB', 'rock', 'key46', 'key47', 'pmu', 'escdog', 'escM', 'carriage', 'paper', 'release']):
            out.append((tag,) + r)
    report['escape'] = out
    finished("Работа механизма спуска", out)
    if verbose:
        for k, v in report.items():
            print(k, len(v))
            for r in v[:12]:
                print('   ', r)
    return report


if __name__ == '__main__':
    run()
