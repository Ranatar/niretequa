"""rev. 0.9c: contact audit -- the parts that drive one another must touch.

For each driving pair and each state where it must drive, the exact distance between the two meshes (FCL, BVH of the
triangles) and the volume of their overlap (manifold intersection). A pair passes when the gap is at most GAP and the
overlap at most OVL in every listed state. Pins pressed into a part and parts screwed together are not listed: they
are joints, not contacts. Usage: python3 -I contacts.py OUT_JSON OUT_TEX"""
import sys, os, math, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402 rev. 0.16b: all tools/ folders
import numpy as np
import fcl
import memtrim as MT
import parts as PT, params as P, scenarios as SC, geo, escape as E

GAP = 0.06          # mm: polygon facets of round parts (12..64 segments) leave up to a few hundredths
OVL = 0.10          # mm3


def _co(m):
    V, F = geo.to_arrays(m)
    o = fcl.BVHModel(); o.beginModel(len(V), len(F)); o.addSubModel(np.asarray(V, float), np.asarray(F, np.int32)); o.endModel()
    return fcl.CollisionObject(o, fcl.Transform())


def _measure(a, b):
    ov = (a ^ b).volume()
    d = fcl.distance(_co(a), _co(b), fcl.DistanceRequest(), fcl.DistanceResult())
    return max(0.0, float(d)), float(ov)


_MS = None


def measure(a, b):
    """rev. 0.18d: kept by the two meshes' keys (tools/rcache.py)"""
    global _MS
    import rcache as RC
    if _MS is None:
        _MS = RC.store('measure', [], 'fcl distance and manifold overlap, v1')
    return _MS.get((RC.mesh_key(a), RC.mesh_key(b)), lambda: _measure(a, b))


K = {k['id']: k for k in PT.key_list()}


def keyst(kid, f):
    k = K[kid]; fr = SC.key_frames(k, 0)
    return PT.State(pressed={k['n']: f}, frames={b: v * f for b, v in fr.items()}, slide_u=(P.MARK_REF_U * f if 'O' in fr else 0))


def PUSHERS():
    return {p.name for p in PT.build(PT.State()) if p.name.startswith('column pusher')}


def groups():
    """(group, title, [(state tag, State)], [(a, b, note)])"""
    out = []
    key = 'k24'
    kk = [k for k in PT.key_list() if k['kind'] == 'char' and P.ROW_CODE[k['r']] & 1][0]['id']
    out.append(('keys', 'клавиша → выбор', [(f'{key} {f}', keyst(key, f)) for f in (0.5, 1.0)],
                [(f'stem {key}', f'lever {key}', 'шток → рычаг'), (f'lever {key}', 'column pusher 4', 'рычаг → толкатель столбца'),
                 ('column pusher 4', 'selector bar r4', 'толкатель → планка r4'), ('selector bar r4', 'selector rod r4', 'планка → стержень'),
                 ('selector rod r4', 'rotate latch pin r4', 'стержень → палец защёлки')]))
    # rev. 0.11: the spaces' pushers (r1 + r4)
    for sp, bb in (('space4', 'r4'), ('space6', 'r1')):
        out.append(('keys', 'пробел → выбор', [(f'{sp} {f}', keyst(sp, f)) for f in (0.5, 1.0)],
                    [(f'lever {sp}', f'column pusher {sp}', 'рычаг → толкатель пробела'),
                     (f'column pusher {sp}', f'selector bar {bb}', f'толкатель → планка {bb}')]))
    out.append(('keys', 'клавиша → выбор', [(f'{kk} 1.0', keyst(kk, 1.0))],
                [(f'lever {kk}', 'selector bar l1', 'рычаг → планка l1'), ('selector bar l1', 'selector rod l1', 'планка → стержень'),
                 ('selector rod l1', 'lift latch pin l1', 'стержень → палец защёлки')]))
    cyc = lambda angs: [(f'{a}°', SC.cycle_state(a, 9, 6)) for a in angs]
    all_a = (0, 60, 90, 105, 120, 150, 190, 205, 230, 300)
    out.append(('cycle', 'кулачки → толкатели', cyc(all_a),
                [('cam rod rotate', 'cam rotate', 'кулачок позиции'), ('cam rod lift', 'cam lift', 'кулачок ряда'),
                 ('cam rod detent', 'cam detent', 'кулачок фиксаторов'), ('cam rod ribbon', 'cam ribbon', 'кулачок ленты')]))
    # rev. 0.14: positive drive of the rotate and lift push rods (return cams and balance beams)
    out.append(('cycle', 'обратные кулачки', cyc((0, 60, 90, 105, 205, 230, 300)),     # in the dwell they stand off 0.5 mm
                [('return rod rotate', 'cam rotate return', 'обратный кулачок позиции'), ('return rod lift', 'cam lift return', 'обратный кулачок ряда')]))
    out.append(('cycle', 'коромысла обратных кулачков', cyc(all_a),
                [('cam rod rotate', 'return rocker rotate', 'палец толкателя в пазу коромысла'), ('return rod rotate', 'return rocker rotate', '—'),
                 ('cam rod lift', 'return rocker lift', '—'), ('return rod lift', 'return rocker lift', '—')]))
    out.append(('cycle', 'держатель челнока', cyc((0, 60, 120, 205, 300)), [('lift collar keeper', 'lift collar half +1', 'лапки под муфтой')]))
    out.append(('cycle', 'кулачок взвода', cyc((0, 60, 90, 120, 150, 190, 230, 300)), [('cam rod hammer', 'cam hammer', 'кулачок молотка')]))
    out.append(('cycle', 'привод деревьев', cyc(all_a),
                [('cam rod rotate', 'rotate drive bellcrank', 'палец толкателя в пазу качалки'), ('cam rod lift', 'lift drive bellcrank', '—'),
                 ('rotate drive bellcrank', 'rotate drive link', 'качалка → тяга'), ('lift drive bellcrank', 'lift drive bail', 'качалка → ведущая планка'),
                 ('rotate drive bail', 'rotate latch pin r8', 'планка → поднятый палец'), ('rotate drive bail', 'rotate latch pin r1', '—'),
                 ('lift drive bail', 'lift latch pin l2', '—'), ('rotate bit pin 3', 'rotate summing lever 3', 'палец ползуна → коромысло'), ('rotate summing lever 3', 'rotate node pin 3', 'коромысло → палец узла'),
                 ('rotate drive link', 'rotate offset lever', 'тяга планки → рычаг смещения'), ('lift drive bail', 'lift offset lever', 'планка → рычаг смещения'),
                 ('rotate offset lever', 'rotate fulcrum pin', 'рычаг смещения → палец опоры'), ('lift offset lever', 'lift fulcrum pin', '—'),
                 ('rotate fulcrum pin', 'rotate amplifier', 'палец опоры → усилитель'), ('rotate amplifier', 'rotate amplifier pin', 'усилитель → палец каретки ленты'),
                 ('rotate input pin', 'rotate amplifier', 'палец узла → усилитель'), ('lift output pin', 'lift bellcrank', 'выход → угловой рычаг'),
                 ('lift bellcrank', 'lift push rod cross pin', 'угловой рычаг → палец толкателя вилки'), ('lift push rod pin', 'lift push rod', 'палец в языке вилки → паз серьги толкателя'),
                 ('lift fork arm pin +1', 'lift collar half +1', 'палец плеча → канавка половины муфты'), ('lift collar half +1', 'shuttle', 'муфта → челнок')]))
    out.append(('cycle', 'фиксаторы и лента', cyc(all_a),
                [('cam rod detent', 'detent link', 'толкатель → тяга фиксаторов'), ('detent link', 'detent pawl', 'язык тяги → клин собачки'),
                 ('row detent link', 'row detent roller', 'тяга → ролик ряда'), ('row detent roller', 'row detent wedge', 'ролик → клин ряда'),
                 ('cam rod ribbon', 'ribbon link', 'толкатель → тяга ленты'), ('ribbon link', 'ribbon vibrator', 'тяга → вибратор')]))
    out.append(('cycle', 'фиксатор позиции введён', cyc((120, 150, 185)), [('detent pawl', 'pulley and detent wheel', 'клин в вырезе колеса')]))
    out.append(('cycle', 'взвод молотка', cyc((0, 60, 90, 120, 150, 190, 300)),
                [('cam rod hammer', 'hammer trip link', 'толкатель → тяга взвода'), ('hammer trip link', 'hammer cocking rod', 'тяга → стержень'),
                 ('hammer cocking rod', 'hammer cocking lever', 'палец стержня в пазу рычага взвода')]))
    out.append(('cycle', 'взвод молотка', cyc((0, 190, 220, 300)), [('hammer cocking lever', 'hammer collar', 'губа рычага взвода под упором втулки')]))
    out.append(('cycle', 'удар', cyc((168,)), [('hammer', 'paper', 'боёк → лист'), ('paper', 'ribbon', 'лист → лента'),
                                                ('ribbon', 'type block 9', 'лента → литера (все литеры — в табл. удара)')]))
    # rev. 0.10: reading the code from the shuttle (target: position 4, row 6 -- ext. ando: w 15, b 7, c 7)
    rc = lambda angs: [(f'{a}°', SC.cycle_state(a, 4, 5)) for a in angs]
    out.append(('read', 'кулачок чтения', rc((0, 100, 125, 135, 145, 160, 175, 190, 230)), [('read rocker', 'cam read', 'ролик коромысла на кулачке')]))
    out.append(('read', 'щупы на зубцах', rc((142, 148)),
                [('feeler W', 'code comb 4', 'щуп W на зубце W'), ('feeler B', 'code comb 4', 'щуп B на зубце B'),
                 ('feeler C', 'code comb 4', 'щуп C на зубце C'), ('read slide B', 'memory sleeve B', 'губа ползунка → ролик повторителя B'),
                 ('read slide C', 'memory sleeve C', 'губа ползунка → ролик повторителя C'), ('W latch pawl', 'W latch rack', 'собачка на храповой планке W'),
                 ('feeler H', 'code comb 4', 'щуп H на зубце H'), ('H slide H', 'H sleeve', 'губа ползунка H → ролик повторителя H')]))
    out.append(('read', 'щупы втянуты', [('покой', PT.State())],
                [('reading retract bar', 'feeler W', 'тяга отвода на лапке W'), ('reading retract bar', 'feeler B', '—'),
                 ('reading retract bar', 'feeler C', '—'), ('read slide B', 'memory sleeve B', 'губа ползунка в покое на ролике')]))
    # rev. 0.15: the height of the tehta (heightblock.py): reading H over silme, reading k_bar (rev. 0.16), an above mark at H = 4 and 10,
    # a mark below (the zero stop), the rest
    import data as D, reader as RD, typeblocks as TB, heightblock as HB
    TB.heights()
    L = D.shuttle_layout()
    sm, sr = next((m, r) for r in range(P.NROWS) for m in range(P.NPOS) if L[r][m] == 0xE024)      # silme
    out.append(('height', 'чтение H (silme)', [(f'{a}°', SC.cycle_state(float(a), sm, sr)) for a in (142, 148)],
                [(f'feeler H', f'code comb {sm}', 'щуп H на зубце H'), ('H slide H', 'H sleeve', 'губа ползунка H → ролик повторителя H')]))
    # rev. 0.16: the font ring on the spokes (dowels, screw heads on the tabs), the reading arm on the post's cap; a tehta reads its zero tabs
    out.append(('read', 'кольцо шрифта и кронштейн головки', [('покой кольца', PT.State())],
                [('font ring', 'shuttle', 'кольцо шрифта на спицах'), ('font ring screws', 'font ring', 'головки винтов на ушках кольца'),
                 ('reading stem and arm', 'reading post', 'кронштейн головки на крышке стойки'), ('reading arm nut', 'reading stem and arm', 'гайка на кронштейне')]))
    # rev. 0.18h: the head swung out for a change of the ring stands on its rest by itself
    out.append(('read', 'головка отведена для смены шрифта', [('отведена', PT.State(head_swing=1.0))],
                [('reading stem and arm', 'reading arm rest', 'кронштейн пазом на опоре')]))
    am, ar = next((m, r) for r in range(P.NROWS) for m in range(P.NPOS) if L[r][m] == 'mark:a')
    out.append(('read', 'чтение техты (нулевые зубцы)', [('техта 148°', SC.cycle_state(148.0, am, ar, slide_u=float(P.MARK_REF_U + 4), frames={'O': 16.0}))],
                [('feeler W', f'code comb {am}', 'щуп W на нулевом зубце'), ('feeler B', f'code comb {am}', '—'), ('feeler C', f'code comb {am}', '—'),
                 ('feeler H', f'code comb {am}', '—')]))
    # rev. 0.16: a nasal bar's cycle reads k_bar from its cell (H tab at k_bar, W, B, C at zero); a tehta's cell reads zeros
    bm, br = next((m, r) for r in range(P.NROWS) for m in range(P.NPOS) if L[r][m] in ('mark:nas', 'mark:nasW'))
    out.append(('height', 'чтение черты (зубец H на k_bar)', [(f'черта {a}°', SC.cycle_state(float(a), bm, br)) for a in (142, 148)],
                [('feeler H', f'code comb {bm}', 'щуп H на зубце k_bar'), ('feeler W', f'code comb {bm}', 'щуп W на нулевом зубце'),
                 ('feeler B', f'code comb {bm}', 'щуп B на нулевом зубце'), ('H slide H', 'H sleeve', 'губа ползунка H → ролик повторителя H')]))
    ab = [(f'H = {k}', PT.State(frames={'O': 16.0}, mem={'H': float(k), 'B': 4.0}, slide_u=P.MARK_REF_U + 4)) for k in (0, 4, 10)]
    out.append(('height', 'надстрочный знак', ab, [('H finger', 'H sleeve', 'палец сдвига на ступени k'), ('shift detent spring', 'shift detent wheel', 'фиксатор качалки в вырезе колеса')]))
    out.append(('height', 'подстрочный знак', [('H = 10, N', PT.State(frames={'O': 16.0, 'N': 16.0}, mem={'H': 10.0, 'C': 4.0}, slide_u=P.MARK_REF_U + 4))],
                [('H finger', 'H bracket', 'палец на нулевом упоре')]))
    out.append(('height', 'покой', [('покой', PT.State())],
                [('H pawl', 'H sleeve', 'собачка H в нуле'), ('H slide H', 'H sleeve', 'губа ползунка на ролике H'),
                 ('H carrier', 'H bracket', 'каретка сдвига на заднем упоре'), ('H drive cup', 'H drive clip', 'стакан привода сдвига на скобе'), ('shift rocker', 'shift rocker spring', 'плечо качалки на пружине троса'),
                 ('line space rack pin', 'line space guide', 'штифт рейки перевода строки на переднем конце паза направляющей'), ('return lever spring', 'line space rack', 'пружина возврата под рейкой'), ('return lever spring', 'line space guide', 'пружина на дне направляющей'), ('line space pawl', 'carriage end plate -1', 'хвост собачки под щитком'),
                 ('return lever', 'line space rack pin', 'паз рычага на штифте рейки'), ('line space rack', 'line space pinion', 'рейка в зацеплении с шестерней')]))
    T = 5.053 * math.radians(6.0); car0 = P.CAR_X_START - 60 * T
    back = lambda d: car0 + 5.053 * math.radians(d)
    es = [('покой', PT.State(car=car0)), ('W = 6, U введён', PT.State(car=car0, frames={'W': 6.0}, u_in=True)),
          ('W = 12, ±u = +1', PT.State(car=car0, frames={'W': 12.0}, u_in=True, pm_u=1))]
    out.append(('escape', 'спуск в покое и при наборе', es,
                [('escapement dog', 'escapement wheel and pinion', 'собачка Д на зубе'), ('escapement stop', 'escapement tape', 'лента на барабане U'),
                 ('bksp tail pin', 'bksp rocker', 'палец хвоста в пазу качалки'), ('back tail pin', 'back rocker', '—'),
                 ('bksp rocker', 'bksp link', 'шаровой шарнир'), ('back rocker', 'back link', '—'),
                 ('backspace arm K', 'bksp link', '—'), ('back lever B', 'back link', '—'), ('backspace arm K', 'back lever B', 'K → палец B'),
                 ('memory holding pawl', 'memory ratchet sector', 'собачка M в секторе')]))
    out.append(('escape', 'палец U введён', es[1:], [('escapement stop finger', 'escapement wheel and pinion', 'палец U у зуба'),
                ('M coupling fork', 'M coupling sleeve', 'вилка подняла втулку (ред. 0.17)'), ('M coupling lever', 'M coupling sleeve', 'рычажок на буртике втулки'),
                ('memory coupling wedge', 'M coupling lever', 'конец рычажка в гнезде клина'), ('memory coupling wedge', 'escapement wheel and pinion', 'клин M в зубьях')]))
    out.append(('escape', 'M в нуле', es[:1], [('memory lever M', 'memory zero stop', 'M на упоре нуля'), ('back pawl', 'back pawl guard', 'собачка B на щитке'),
                ('M coupling lever', 'M coupling sleeve', 'рычажок клина на буртике втулки (ред. 0.17)'), ('M coupling sleeve', 'memory lever M', 'втулка на ступице M'),
                ('M sector stem', 'escapement bracket', 'головка стержня сектора на верхней плите')]))
    bk = PT.State(car=back(E.BKSP_DEG - E.B_CATCH), pressed={46: 1.0})
    bl = PT.State(car=back(E.b_angle(PT.State(pressed={47: 1.0}, esc_mem=8)) - E.B_CATCH), pressed={47: 1.0}, esc_mem=8)
    out.append(('escape', 'забой и «назад на литеру»', [('забой', bk), ('назад, w = 8', bl)],
                [('back pawl', 'escapement wheel and pinion', 'собачка B ведёт колесо'), ('bksp tail pin', 'bksp rocker', '—'),
                 ('back tail pin', 'back rocker', '—')]))
    out.append(('escape', 'забой: K ведёт B', [('забой', bk)], [('backspace arm K', 'back lever B', 'K → палец B')]))
    out.append(('escape', '«назад на литеру»: клин M', [('назад, w = 8', bl)],
                [('memory coupling wedge', 'escapement wheel and pinion', 'клин M в зубьях (люфт 1,2°)')]))
    # rev. 0.11: the margin stops on the abutment: the left one at the line's start, the right one at its end
    out.append(('carriage', 'поля: упор левого поля в начале строки', [('начало строки', PT.State(car=P.CAR_X_START))],
                [('margin stop L', 'margin abutment', 'упор левого поля на упоре полей')]))
    out.append(('carriage', 'поля: упор правого поля в конце строки', [('конец строки', PT.State(car=P.CAR_X_END))],
                [('margin stop R', 'margin abutment', 'упор правого поля на упоре полей')]))
    # rev. 0.11: the idle cycle: the lock levers on the pins' heads (pins in), at rest and while the cam is low
    idl = [('запоры введены, покой', PT.State(lock_read=1.0, lock_hammer=1.0)),
           ('запоры введены, 145°', PT.State(lock_read=1.0, lock_hammer=1.0, cycle=145.0)),
           ('запоры на полпути', PT.State(lock_read=0.5, lock_hammer=0.5))]
    out.append(('idle', 'холостой цикл: рычажки запоров', idl,
                [('read lock lever', 'read lock pin', 'рычажок на головке штыря чтения'),
                 ('hammer lock lever', 'hammer lock pin', 'рычажок на головке штыря удара')]))
    # rev. 0.27: what the model moves by formula and no pair above reached (driven.py: every way of moving hangs on a tested pair)
    def ks(kid, f, tier):
        k = K[kid]; fr = SC.key_frames(k, tier)
        return PT.State(pressed={k['n']: f}, frames={b: v * f for b, v in fr.items()}, tier=tier, slide_u=(P.MARK_REF_U * f if 'O' in fr else 0))
    mk = next(k['id'] for k in PT.key_list() if 'O' in SC.key_frames(k, 1) and 'N' in SC.key_frames(k, 1))      # a mark below, on the shift
    ltr = [(f'{key} {f}', ks(key, f, 0)) for f in (0.5, 1.0)]
    out.append(('frames', 'пластина клавиши → рамка', ltr, [(f'grub {key} R0', 'bail R bar A', 'винт пластины жмёт рамку R')]))
    for c in range(P.NPOS):
        kc = f'k0{c}'; bits = [b for b, v in (('r1', 1), ('r2', 2), ('r4', 4), ('r8', 8)) if c & v]
        if f'column pusher {c}' in PUSHERS():
            out.append(('keys', 'клавиша → столбец', [(kc, keyst(kc, 1.0))], [(f'lever {kc}', f'column pusher {c}', 'рычаг → толкатель')] +
                        [(f'column pusher {c}', f'selector bar {b}', 'толкатель → планка') for b in bits]))
    k2 = next(k['id'] for k in PT.key_list() if k['kind'] == 'char' and P.ROW_CODE[k['r']] & 2)
    out.append(('keys', 'клавиша → ряд', [(k2, keyst(k2, 1.0))], [(f'lever {k2}', 'selector bar l2', 'рычаг → планка l2'), ('selector bar l2', 'selector rod l2', 'планка → стержень')]))
    out.append(('keys', 'клавиша → ряд', [('регистр', PT.State(tier=1, pressed={-5: 1.0}, bits=('l4',)))], [('lever shift', 'selector bar l4', 'рычаг регистра → планка l4')]))
    six = [(f'space6 {f}', ks('space6', f, 0)) for f in (0.5, 0.9, 1.0)]
    out.append(('frames', 'рамка → повторитель', six, [('bail W plate -1', 'W follower', 'балка и губа рамки W ведут ролик'),
                ('bail W plate +1', 'bail W spring +1', 'рамка на пружине')]))
    mks = [(f'{mk} {f}', ks(mk, f, 1)) for f in (0.25, 0.5, 0.75, 1.0)]
    out.append(('frames', 'рамка → повторитель', mks, [('bail O lip', 'O follower', 'губа рамки O ведёт ролик', 0.1),
                ('O follower', 'O rod A rear', 'повторитель O → тяга A'),
                ('bail O plate +1', 'bail O spring +1', 'рамка на пружине'), ('bail N plate +1', 'bail N spring +1', '—')]))
    out.append(('frames', 'рамка → повторитель', [(f'N {v}', PT.State(frames={'N': v})) for v in (0.0, 0.5, 1.0)],
                [('bail N plate +1', 'stop selector lever', 'ролик рычага N на балке'), ('stop selector lever', 'stop finger', 'рычаг N → щуп упора')]))
    res = [(f'R {v}', PT.State(frames={'R': v})) for v in (2.0, 3.0, 4.0, 5.0)]
    out.append(('frames', 'сброс памяти рамкой R', [(f'R {v}', PT.State(frames={'R': v})) for v in (1.0, 2.0, 3.0, 4.0, 8.0, 16.0)],
                [('bail R lip', 'memory sleeve R', 'губа рамки R ведёт ролик втулки R', 0.1)]))
    out.append(('frames', 'сброс памяти рамкой R', res,
                [('memory trip hub R', 'reset dog', 'палец втулки R → откидная собачка'), ('reset dog', 'memory pawl lifter', 'собачка на упоре подъёмника'),
                 ('memory pawl lifter', 'memory pawl B', 'подъёмник → собачка B'), ('memory pawl lifter', 'memory pawl C', 'подъёмник → собачка C')]))
    out.append(('frames', 'сброс памяти H (трос)', [(f'R {v}', PT.State(frames={'R': v}, mem={'H': 6.0})) for v in (3.0, 5.0)],
                [('H pawl lifter', 'H pawl', 'подъёмник → собачка H', 0.2)]))
    sh = [(f'регистр {v}', PT.State(tier=v, pressed={-5: v})) for v in (0, 1)]
    out.append(('frames', 'регистр → салазки', sh, [('lever shift', 'tier crank', 'рычаг регистра → кривошип'), ('tier crank pin', 'tier carriage -1', 'палец в пазу салазок'),
                ('tier arm pin', 'tier carriage +1', '—')]))
    for sp, sd in (('space4', '-1'), ('space6', '+1')):
        out.append(('frames', 'пробел → запоры холостого цикла', [(f'{sp} {v}', PT.State(pressed={K[sp]['n']: v})) for v in (0.5, 1.0)],
                    [(f'lever {sp}', f'idle crank {sd}', 'рычаг пробела → кривошип вала')]))
    below = [('знак снизу', PT.State(frames={'O': 16.0, 'N': 16.0}, mem={'C': 9.0, 'H': 6.0}, slide_u=P.MARK_REF_U + 9))]
    above = [('знак сверху', PT.State(frames={'O': 16.0}, mem={'B': 4.0, 'H': 6.0}, slide_u=P.MARK_REF_U + 4))]
    out.append(('stops', 'отвод узла', below + above,
                [('O rod A rear', 'O rod A spring', 'пружина тяги A'), ('O rod A front', 'O rod A spring', '—', None, 0.15), ('O rocker', 'O rod A front', 'тяга A → качалка'),
                 ('O rocker', 'O rod B', 'качалка → тяга B'), ('O bellcrank', 'O rod B', 'тяга B → угловой рычаг', 0.12), ('O bellcrank', 'O post', 'угловой рычаг → узел'),
                 ('stop bellcrank', 'stop feeler', 'щуп узла → угловой рычаг'), ('stop bellcrank', 'stop carrier', 'угловой рычаг → каретка упоров'),
                 ('stop carrier', 'stop finger', 'палец на каретке'), ('stop selector lever', 'stop finger', 'рычаг N → палец')]))
    out.append(('stops', 'отвод узла: память', above, [('stop finger', 'memory sector B', 'палец на ступени сектора B')]))
    out.append(('stops', 'отвод узла: память', below, [('stop finger', 'memory sleeve C', 'палец на ступени сектора C')]))
    out.append(('stops', 'сдвиг листа', above, [('H drive cup', 'shift drive spring', 'трос O → стакан → пружина'), ('H carrier', 'shift drive spring', 'пружина → каретка сдвига'),
                ('shift rocker', 'shift detent spring', 'качалка → фиксатор'), ('shift detent spring', 'shift detent wheel', 'фиксатор → валик'),
                ('shift rocker spring', 'shift rocker', 'пружина качалки', None, 0.8)]))
    out.append(('cycle', 'пуск цикла', [(f'R {v}', PT.State(frames={'R': v})) for v in (14.5, 15.5, 16.0)],
                [('bail R plate +1', 'cycle trip lever', 'балка R → качалка спуска'), ('cycle trip lever pin', 'cycle trip link', 'качалка → тяга'),
                 ('cycle trip link', 'cycle stop latch hook pin', 'крючок → защёлка')]))
    out.append(('cycle', 'пуск цикла', [('O 16', PT.State(frames={'O': 16.0}, tier=1, slide_u=P.MARK_REF_U))], [('bail O plate +1', 'cycle trip lever', 'балка O → качалка спуска')]))
    out.append(('cycle', 'останов и запорная гребёнка', [('покой', PT.State())], [('cycle stop arm', 'cycle stop latch', 'рычаг останова у зуба защёлки')]))
    out.append(('cycle', 'останов и запорная гребёнка', [(f'{a}°', PT.State(cycle=float(a), lock=PT.cam_lift('lock', float(a)))) for a in (8, 15, 25, 60, 200, 340, 350)],
                [('cycle stop arm', 'lock link', 'торцевой кулачок → палец запорной тяги')]))
    gr = cyc((0, 13, 47, 60, 200))
    out.append(('cycle', 'передача завода и регулятор', gr,
                [('barrel gear', 'int1 pinion', 'барабан → первый вал (зазор зубьев)', 0.25), ('int1 gear', 'int2 pinion', 'первый вал → второй', 0.15),
                 ('bevel gear 24', 'bevel pinion 12', 'второй вал → продольный', 0.15, 0.12), ('bevel lay 1:1', 'bevel cycle 1:1', 'продольный вал → цикловой', 0.15),
                 ('governor gear', 'governor pinion', 'цикловой вал → регулятор', 0.2)]))
    out.append(('cycle', 'завод', [('покой', PT.State())],
                [('winding pinion', 'winding gear', 'ручка → задний барабан (зазор зубьев)', 0.25), ('winding click', 'winding ratchet', 'собачка у зуба храповика', 0.08),
                 ('winding chain', 'chain wheel rear', 'звёздочка → цепь', None, 0.4), ('winding chain', 'chain wheel front', 'цепь → звёздочка', None, 0.4),
                 ('rear mainspring', 'rear arbor hub pin 1', 'пружина на пальце втулки', 0.12), ('mainspring', 'barrel arbor hub pin 1', '—', 0.12),
                 ('mainspring', 'barrel wall hook pin 1', 'пружина на пальце барабана'), ('rear mainspring', 'rear wall hook pin 1', '—')]))
    ring = [c for c in np.linspace(P.CAR_X_END + 40.0, P.CAR_X_END + 32.0, 5)]
    out.append(('carriage', 'звонок', [(f'x {c:.0f}', PT.State(car=float(c))) for c in ring],
                [('margin stop R', 'bell finger', 'кулачок упора правого поля → палец'), ('bell finger tab', 'bell lever', 'ушко пальца на упоре рычага')]))
    out.append(('carriage', 'двигатель каретки', [('покой', PT.State()), ('конец строки', PT.State(car=P.CAR_X_END))],
                [('carriage motor cord', 'carriage end plate -1', 'шнур в ушке стенки каретки', 0.25)]))
    out.append(('carriage', 'возврат каретки: перевод строки', [(f'рычаг {v}', PT.State(ret_lever=v)) for v in (0.3, 0.6, 1.0)],
                [('line space pawl', 'line space ratchet', 'собачка → храповик валика'), ('line space pinion', 'line space rack', 'рейка → шестерня')]))
    return out


def run(progress=None):
    rows = []
    cache = {}
    G = groups(); last = {(g[0], tag): i for i, g in enumerate(G) for tag, _ in g[2]}
    for n_, (grp, title, states, pairs) in enumerate(G):
        if progress:
            progress.note(f"Рабочие контакты · {title} · положений {len(states)}, пар {len(pairs)}")
        per = {(a, b): [] for a, b, *_ in pairs}
        need = {n for a, b, *_ in pairs for n in (a, b)}
        MT.trim(3000)
        for tag, st in states:
            key = (grp, tag)
            if key not in cache or not need <= set(cache[key]):      # rev. 0.18: only the parts the pairs ask (memory)
                cache[key] = {p.name: p.mesh for p in PT.build(st) if p.name in need}
            ps = cache[key]
            for a, b, *_ in pairs:
                per[(a, b)].append((tag,) + measure(ps[a], ps[b]))
        for k_ in [k_ for k_ in cache if last[k_] <= n_]:              # rev. 0.27: no longer asked for (memory)
            del cache[k_]
        for a, b, note, *lim in pairs:
            r = per[(a, b)]
            gmax = max(x[1] for x in r); gmin = min(x[1] for x in r); omax = max(x[2] for x in r)
            ok = gmax <= (lim[0] if lim and lim[0] is not None else GAP) and omax <= (lim[1] if len(lim) > 1 else OVL)      # rev. 0.27: gears stand with their play
            if progress and not ok:
                progress.note(f"  {a} / {b} · зазор до {gmax:.3f} мм, пересечение до {omax:.3f} мм³")
            rows.append(dict(group=grp, title=title, a=a, b=b, note=note, n=len(r), gap_min=round(gmin, 3), gap_max=round(gmax, 3),
                             ovl_max=round(omax, 3), ok=bool(ok), worst=max(r, key=lambda x: (x[1], x[2]))[0]))
    return rows


def tex(rows):
    out = []
    last = None
    for r in rows:
        if r['title'] != last:
            out.append(f"\\multicolumn{{5}}{{@{{}}l}}{{\\emph{{{r['title'].replace('→', '—').replace('_', '\\_')}}}}} \\\\")
            last = r['title']
        nm = (r['a'] + ' — ' + r['b']).replace('_', '\\_')
        out.append(f"\\texttt{{\\footnotesize {nm}}} & {r['n']} & {r['gap_max']:.3f}".replace('.', '{,}') +
                   f" & {max(0.0, r['ovl_max']):.2f}".replace('.', '{,}') + f" & {'да' if r['ok'] else '\\textbf{нет}'} \\\\")
    return '\n'.join(out) + '\n'


if __name__ == '__main__':
    rows = run()
    json.dump(rows, open(sys.argv[1], 'w'), ensure_ascii=False, indent=1)
    open(sys.argv[2], 'w').write(tex(rows))
    bad = [r for r in rows if not r['ok']]
    print('contacts', len(rows), 'failed', len(bad))
    for r in bad:
        print('  ', r)
