"""Stage 1 (spec §3.4): the full list of the machine's springs, numbers taken from the code where they are, from the
document's text otherwise; a spring without a number is k = None, status 'missing' (never invented).
Writes data/springs.json (manual edits of 'points' and 'note' survive: the key is the name).
Usage: python3 -I tools/physics/springs.py"""
import sys, os, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402 rev. 0.16b: all tools/ folders
import units as U
import params as P

LJ = json.load(open(os.path.join(paths.MODEL, 'links.json')))
MJ = json.load(open(os.path.join(paths.MODEL, 'motor.json')))


def sp(name, a, b, kind, k=None, preload=None, travel=None, unit='N/mm', source='', status='described', part=None, note=''):
    return dict(name=name, a=a, b=b, kind=kind, k=k, k_unit=unit, preload=preload, travel=travel, points=None, part=part,
                source=source, status=status, note=note)


def build():
    out = []
    fr = LJ['frames']
    for f in ('R', 'W', 'O', 'N'):
        d = fr[f]
        for s in (-1, +1):
            # links.frames: F_pre, k are for the frame (two springs in parallel): one spring carries half
            out.append(sp(f'bail {f} spring {s:+d}', f'bail {f} plate {s:+d}', f'bail {f} guides {s:+d}', 'compression',
                          k=d['k'] / 2, preload=d['F_pre'] / 2, travel=d['travel'], source='links.json frames.' + f + ' (F_pre, k of the frame / 2)',
                          status='modeled', part=f'bail {f} spring {s:+d}', note='5,2×0,5 мм на задней направляющей'))
    st = LJ['stops']
    out.append(sp('slide return spring', 'U-frame base', 'zero stop', 'extension', k=None, preload=st['F_return'], travel=P.SLIDE_MAX,
                  source='links.json stops.F_return (1 N); main.tex «около 1 Н»', status='modeled', part='slide return spring',
                  note='жёсткость не задана'))
    out.append(sp('O rod A spring', 'O rod A rear', 'O rod A front', 'compression', k=0.12, preload=st['F_spring'][0], travel=None,
                  source='links.py stops (F_pre 1,5 Н, k_sp 0,12 Н/мм; до 2,26 Н)', status='modeled', part='O rod A spring'))
    import links as LK_                     # rev. 0.21
    B_ = LK_.LIFT_BAL
    out.append(sp('lift balance spring', 'lift fork', 'lift fork bracket', 'torsion', k=B_['k'], unit='N*mm/deg', preload=B_['T0'], travel=36.2,
                  source='links.LIFT_BAL: момент веса челнока и вилки на оси вилки 198 Н·мм в покое, 160 на верхнем ряду', status='decided', part='lift balance spring',
                  note='13,3×1,3 мм, 13 витков, закручена на 193° в покое; ножки в кронштейне и в плече вилки (ред. 0.21)'))
    for n_ in ('B', 'C'):
        out.append(sp(f'read slide return spring {n_}', f'read slide {n_}', 'read slide stops', 'compression', k=0.0087, preload=0.04, travel=9.0,
                      source='reader.receivers: 3×0,15 мм, 25 витков', status='decided', part=f'read slide return spring {n_}', note='возвращает ползунок вверх: сектор остаётся на собачке (ред. 0.21)'))
    out.append(sp('H slide return spring', 'H slide H', 'H bracket', 'compression', k=0.0087, preload=0.04, travel=10.0,
                  source='heightblock.h_block: 3×0,15 мм, 25 витков', status='decided', part='H slide return spring', note='возвращает ползунок H вверх: сектор остаётся на собачке (ред. 0.21)'))
    h = LJ['hammer']
    # rev. 0.14: the spring sits between the cocking lever and the hammer (preload T0 holds the hammer's tab on the
    # lip; wound 21.4 deg against the sear; 3.4 deg left at the blow)
    out.append(sp('hammer spring', 'hammer collar', 'hammer cocking lever', 'torsion', k=h['k_t_Nmm_per_deg'], unit='N*mm/deg',
                  preload=h['T0_Nmm'], travel=h['lever_deg'],
                  source='links.json hammer (T0 15 Н·мм, k; энергия полёта 20 мДж) — ред. 0.14', status='modeled', part='hammer spring',
                  note='между рычагом взвода и молотком; на шептале — T_release, на листе — T_sheet'))
    out.append(sp('hammer rod return spring', 'hammer cocking rod', 'U-frame arm and hammer post', 'compression', preload=h['rod_return_N'],
                  source='ред. 0.14: толкатель взвода идёт за спадом кулачка (175..330°)', status='decided', part='hammer rod return spring',
                  note='ред. 0.16e: деталь в модели: от ушка стойки на зажим толкателя'))
    out.append(sp('hammer sear spring', 'hammer sear', 'U-frame arm and hammer post', 'torsion/flat', preload=0.3,
                  source='ред. 0.14: шептало падает перед зубом втулки', status='decided', part='hammer sear spring',
                  note='ред. 0.16e: деталь в модели: кручения на оси шептала'))
    out.append(sp('rotate tape tensioner spring', 'rotate tape tensioner', 'tape clamp', 'extension', preload=P.TAPE_PRELOAD_N,
                  source='ред. 0.14: замкнутая лента поворота; ступень 2б: params.TAPE_PRELOAD_N (ветви не провисают на настоящем законе вала)', status='decided', part='rotate tape tensioner spring',
                  note='ред. 0.16e: деталь в модели (была только деталь натяжителя): от стойки натяжителя к ушку плиты каретки'))
    # rev. 0.14 stage 2b: the governor's brake (gramophone type) -- its leaf springs set the speed with the plate's screw
    for i in (1, 2, 3):
        out.append(sp(f'governor leaf spring {i}', 'governor sliding collar', 'governor fixed collar', 'flat (leaf)', preload=0.0,
                      source='ред. 0.14, ступень 2б: тормоз регулятора; уставка — params.GOV_T_FREE, винтом шайбы', status='decided',
                      part=f'governor leaf spring {i}'))
    for b in ('r1', 'r2', 'r4', 'r8', 'l1', 'l2', 'l4'):
        out.append(sp(f'selector bar return spring {b}', f'selector bar {b}', 'selector comb', 'compression', preload=0.2,
                      source='ред. 0.14 (узел G: планки r2, r8 опускались весом и на 15° не возвращались)', status='decided',
                      part=f'selector bar return spring {b}', note='ред. 0.16e: деталь в модели: сжатия от гребёнки на штырьке вниз на планку (было «растяжения, все планки»)'))
    out.append(sp('row detent wedge spring', 'row detent wedge', 'row detent wedge lug', 'extension', preload=0.5,
                  source='ред. 0.14 (ступень 1: клин и ролик фиксатора ряда падали)', status='modeled', part='row detent wedge spring'))
    s = MJ['spring']
    out.append(sp('mainspring', 'spring barrel', 'barrel arbor', 'spiral (заводная)', k=None, preload=s['M_max'], unit='N*m',
                  source=f"motor.json spring (M_max {s['M_max']:.2f} Н·м, M_avg {s['M_avg']:.2f} Н·м, 32×0,8 мм, ~6,3 м; сталь {P.SPRING_SIG:.0f} МПа)", status='modeled', part='mainspring',
                  note='момент по заводу — motor.py; в цикле — на валу tau_C = 17 мН·м'))
    out.append(sp('rear mainspring', 'rear barrel', 'rear arbor', 'spiral (заводная)', k=None, preload=s['M_max2'], unit='N*m',
                  source=f"motor.json spring (M_max {s['M_max2']:.2f} Н·м, {s['b2']:.0f}×{s['t2']:.1f} мм, {s['L2'] / 1000:.1f} м; сталь {P.SPRING_SIG:.0f} МПа)", status='modeled', part='rear mainspring',
                  note='вторая пружина, последовательно с первой: цепь 1:1 между осями барабанов (ред. 0.19)'))
    lt = LJ['selection']['latch']
    for b in ('r1', 'r2', 'r4', 'r8'):
        out.append(sp(f'latch pin spring {b}', f'rotate latch pin {b}', 'rotate bit slider ' + b, 'compression', preload=lt['spring_N'],
                      source='links.json selection.latch.spring_N', status='described', part=f'latch pin spring {b}',
                      note='палец защёлки 3 мм «с пружиной вниз»; ред. 0.16e: деталь в модели: от буртика пальца к ползуну'))
    for b in ('l1', 'l2', 'l4'):
        out.append(sp(f'latch pin spring {b}', f'lift latch pin {b}', 'lift bit slider ' + b, 'compression', preload=lt['spring_N'],
                      source='links.json selection.latch.spring_N', status='described', part=f'latch pin spring {b}', note='как у r1..r8'))
    fo = LJ['selection']['forces']
    for t, bits, kind in (('rotate', ('r1', 'r2', 'r4', 'r8'), 'compression'), ('lift', ('l1', 'l2', 'l4'), 'extension')):
        for b in bits:
            out.append(sp(f'{t} slider return spring {b}', f'{t} bit slider {b}', f'{t} guide plate', kind, preload=fo['F_return'],
                          source='links.json selection.forces.F_return (0,4 Н на ползун)', status='described', part=f'{t} slider return spring {b}',
                          note='возврат ползуна разряда; жёсткость не задана; ред. 0.16e: деталь в модели (сжатия в языке направляющей плиты)' if t == 'rotate' else
                          'возврат ползуна разряда; жёсткость не задана; ред. 0.16e: деталь в модели (растяжения к стойке на полосе плиты)'))
    for ch in P.READ_CH:
        # rev. 0.16f: two compression springs per feeler (reader.py), on rods either side of it, on its yoke
        for sd in ('-1', '+1'):
            out.append(sp(f'feeler spring {ch} {sd}', f'feeler {ch}', 'reading head', 'compression',
                          k=round((P.read_f(ch, 0.0) - P.read_f(ch, P.READ_TRAVEL)) / 2 / P.READ_TRAVEL, 4), preload=round(P.read_f(ch, 0.0) / 2, 3),
                          travel=P.READ_TRAVEL, source='params.READ_F_SPRING (в конце хода), READ_F_RATIO (в покое), ред. 0.16f', status='described',
                          part=f'feeler spring {ch} {sd}',
                          note=f'одна из двух пружин щупа {ch} (сбоку от него, на прутке, на поперечину хвоста); вдвоём {P.read_f(ch, 0.0):.2f} Н в покое, {P.read_f(ch, P.READ_TRAVEL):.2f} Н в конце хода; '
                               f'нагрузка щупа {P.READ_F_LOAD[ch]} Н (params.READ_F_LOAD); ред. 0.16f: деталь в модели (была «длинная, почти постоянная» без места)'))
    out.append(sp('escapement stop return spring', 'escapement stop return tape', 'escapement stop return post', 'extension', k=0.004, preload=0.17,
                  travel=16.0, source='links.json escape.spring_N (0,2 Н с ред. 0.10); ред. 0.16f: 0,17 Н + 0,004 Н/мм (в среднем 0,2)', status='described',
                  part='escapement stop return spring',
                  note='возврат упора U в ноль; ред. 0.16f: деталь в модели — вторая лента с верха барабана U к длинной пружине на стойке на заднем профиле'))
    for m in ('B', 'C'):
        out.append(sp(f'memory pawl spring {m}', f'memory pawl {m}', 'sector bracket', 'torsion', preload=LJ['sectors']['ratchet']['pawl_spring_N'],
                      source='links.json sectors.ratchet.pawl_spring_N; note детали', status='described', part=f'memory pawl spring {m}',
                      note='ред. 0.16e: деталь в модели: кручения на оси собачки'))
        out.append(sp(f'sector return spring {m}', f'memory sleeve {m}', 'sector axis', 'torsion', source='main.tex рис. «Сектор памяти»: «пружина возвращает сектор в ноль»',
                      status='missing', part=f'sector return spring {m}', note='числа нет нигде; ред. 0.16e: деталь в модели: кручения на трубке сектора'))
    # rev. 0.15: the H block (heightblock.py)
    import heightblock as HB_
    out.append(sp('memory pawl spring H', 'H pawl', 'H bracket', 'flat/torsion', preload=LJ['sectors']['ratchet']['pawl_spring_N'],
                  source='как у B и C (heightblock.py)', status='described', part='memory pawl spring H', note='ред. 0.16e: деталь в модели: кручения на оси собачки'))
    out.append(sp('sector return spring H', 'H sleeve', 'H axle', 'torsion', preload=0.15, source='heightblock.py: «пружина к нулю 0,15 Н·мм»',
                  status='described', part='sector return spring H', note='меньше нагрузки щупа H (0,3 Н) на ролике 16 мм; ред. 0.16e: деталь в модели'))
    out.append(sp('H carrier spring', 'H carrier', 'H bracket', 'extension', k=round(HB_.hcs_rate(), 4), preload=HB_.HCS['F0'], travel=10.5, source='heightblock.HCS: возврат каретки сдвига (ред. 0.24a)',
                  status='calculated', part='H carrier spring', note='3×0,2 мм, 30 витков; была 0,5 Н + 0,08 Н/мм'))
    out.append(sp('shift drive spring', 'H drive cup', 'H carrier', 'compression', k=round(HB_.drive_rate(), 4), preload=HB_.DRV['F0'], travel=11.1,
                  source='heightblock.DRV, bar_timing.py: трос O тянет каретку сдвига через неё (ред. 0.24a: сжатия, внутри каретки)', status='calculated', part='shift drive spring',
                  note='с 0.16 черта читает k_bar в своём цикле: лист должен опуститься между 118° и 158°'))
    out.append(sp('shift rocker spring', 'shift rocker', 'shift cable end', 'compression', k=round(HB_.rocker_rate(), 4), preload=HB_.RCK_S['F0'], travel=9.6, source='heightblock.RCK_S: возврат качалки (ред. 0.24a)',
                  status='calculated', part='shift rocker spring', note='3,6×0,2 мм, 9 витков'))
    # rev. 0.16: the friction clamp is gone: a leaf on the rocker holds the detent wheel on the roller's shaft
    out.append(sp('shift detent spring', 'shift detent spring', 'shift detent wheel', 'leaf', preload=1.5,
                  source='heightblock.py: фиксатор качалки в вырезе колеса (ред. 0.16)', status='described', part='shift detent spring',
                  note='держит валик против сопротивления листа при сдвиге; рычаг возврата перещёлкивает его на 4 выреза'))
    out.append(sp('return lever spring', 'line space rack', 'line space guide', 'compression', preload=1.5, travel=17.9,
                  source='parts.py return_lever: LS_SPRING_N (ред. 0.16)', status='modeled', part='return lever spring',
                  note='под рейкой перевода строки: держит рейку на верхних концах пазов и рычаг через штифт'))
    out.append(sp('line space pawl spring', 'line space pawl', 'line space pinion', 'flat/torsion', preload=0.2,
                  source='parts.py return_lever: собачка храповика перевода строки (ред. 0.16)', status='described',
                  part='line space pawl spring', note='ред. 0.16e: деталь в модели: кручения на оси собачки'))
    out.append(sp('escapement dog spring', 'escapement dog', 'dog release sheath stop', 'compression', preload=0.3,
                  source='note детали escapement dog (0,3 Н)', status='described', part='escapement dog spring',
                  note='ред. 0.16e: деталь в модели: на тросе освобождения между хвостом собачки и упором оболочки'))
    out.append(sp('back pawl spring', 'back pawl', 'back lever B', 'torsion/flat', preload=0.2, source='note детали back pawl (0,2 Н)', status='described',
                  part='back pawl spring', note='ред. 0.16e: деталь в модели: кручения на пальце рычага B'))
    out.append(sp('bksp link spring', 'bksp link', 'backspace arm K', 'compression (в тяге)', source='note bksp link; main.tex §«Забой»', status='missing',
                  part='bksp link spring', note='«остаток забирает пружина в тяге»; числа нет; подбор по стенду Э2; ред. 0.16e: деталь в модели'))
    out.append(sp('back link spring', 'back link', 'back lever B', 'compression (в тяге)', source='note back link; main.tex', status='missing',
                  part='back link spring', note='подбор по стенду Э2; ред. 0.16e: деталь в модели'))
    out.append(sp('memory lever M return spring', 'M return cord', 'escapement bracket', 'extension (шнур на ступице M)', k=0.0024, preload=0.12, travel=16.7,
                  source='ред. 0.17: escsw.MCORD — 0,12 Н в нуле, 0,16 Н при w = 17 на радиусе 9,4 мм (1,1–1,5 Н·мм)', status='decided',
                  part='memory lever M return spring', note='ред. 0.17: растяжения на стойке средней плиты, шнур в канавке ступицы M (была кручения над ступицей: там теперь втулка клина)'))
    out.append(sp('memory holding pawl spring', 'memory holding pawl', 'memory lever M', 'flat', source='main.tex: собачка M в храповом секторе', status='missing',
                  part='memory holding pawl spring', note='ред. 0.16e: деталь в модели: проволочная ножка на рычаге M'))
    # rev. 0.27: the springs of the drives built then (driven.py)
    for n_, a_, b_, kd, k_, u_, f_, tr_, note_ in (
            ('tier spring', 'tier crank', 'key return bar post -1', 'torsion', 0.35, 'N*mm/deg', 30.0, 24.8, 'возвращает салазки регистра вперёд'),
            ('lock spring', 'lock link', 'W latch wire post', 'compression', 0.3, 'N/mm', 1.5, 1.55, 'прижимает палец запорной тяги к торцевому кулачку'),
            ('stop selector spring', 'motor cheek 175', 'stop selector lever', 'compression', 0.045, 'N/mm', 0.6, 1.8, 'ведёт рычаг N вслед за балкой рамки N'),
            ('H finger spring', 'H finger', 'H carrier', 'compression', 0.0156, 'N/mm', 0.02, 5.0, 'возвращает палец сдвига после знака снизу'),
            ('cycle trip spring', 'cycle trip link', 'cycle trip post', 'compression', 0.13, 'N/mm', 0.3, 2.3, 'возвращает тягу и качалку спуска')):
        out.append(sp(n_, a_, b_, kd, k=k_, unit=u_, preload=f_, travel=tr_, source='ред. 0.27: driven.py', status='decided', part=n_, note=note_))
    out.append(sp('stop carrier spring', 'stop carrier', 'stop carrier rod clip 0', 'compression', source='note stop carrier: «пружина к ролику»', status='missing',
                  part='stop carrier spring', note='ред. 0.16e: деталь в модели: сжатия на направляющей от шплинта к бобышке каретки (была растяжения)'))
    out.append(sp('carriage drive spring', 'carriage motor barrel', 'carriage motor arbor', 'спиральная в барабане, с улиткой (двигатель каретки)', preload=P.CAR_SPRING_N,
                  source='ред. 0.14: params.CAR_SPRING_N (узел D: подача с 200°; ступень 2б: 7 Н — успокоение на пальце U до собачки Д на настоящем законе вала); ред. 0.16g: 8 Н — с инерцией двигателя', status='decided',
                  part='carriage drive spring',
                  note='ред. 0.16f: деталь в модели — лента 13×0,2×1470 мм в барабане Ø31 на левой стойке каретки; улитка R 9,5→5 мм выравнивает тягу шнура до 8 Н по всей строке '
                       '(ред. 0.16g; момент пружины 76→40 Н·мм, натяг 5,4 оборота в конце строки); натяг — храповиком на оси; инерция барабана в узле D (на радиусе 5 мм)'))
    # rev. 0.16e: these two are not separate springs: the pawl and the lever are printed flexures
    out.append(sp('W latch pawl spring', 'W latch pawl', 'W wire bracket', 'flat (гибкая собачка)', source='contacts: собачка на храповой планке W', status='missing',
                  part='W latch pawl', note='ред. 0.16e: отдельной пружины нет — собачка гибкая: её верхнее плечо 3×2 мм PETG прижато к храповой планке'))
    out.append(sp('pm-u detent spring', 'pm-u eccentric', 'pm-u detent', 'flat (гибкий рычажок)', source='деталь pm-u detent (фиксатор эксцентрика ±u)', status='missing',
                  part='pm-u eccentric', note='ред. 0.16e: отдельной пружины нет — рычажок ±u (полоса 3×2 мм PETG, 16 мм) пружинит и держит шарик в гнезде гребёнки'))
    out.append(sp('carriage release key spring', 'carriage release key', 'carriage release bracket', 'torsion', source='main.tex: «Когда клавиша отпущена, пружина собачки вводит её»',
                  status='described', part='carriage release key spring', note='возврат — пружиной собачки Д (0,3 Н) через трос; ред. 0.16e: деталь в модели: кручения на оси снаружи щеки держит клавишу при слабом тросе'))
    out.append(sp('read lock spring', 'read lock pin', 'read rocker bracket', 'compression', source='§«Холостой цикл»', status='missing', part='read lock spring',
                  note='возврат штыря запора чтения; ред. 0.16e: деталь в модели: сжатия на штыре между направляющей и головкой'))
    out.append(sp('hammer lock spring', 'hammer lock pin', 'hammer lock guide', 'compression', source='§«Холостой цикл»', status='missing', part='hammer lock spring',
                  note='возврат штыря запора удара; ред. 0.16e: деталь в модели: сжатия на штыре между направляющей и головкой'))
    # rev. 0.14b: one spring per key of letters and spaces, under the lever on the bar at y = params.KRS_Y (the stem has
    # no room for one); the stem's collar with a rubber pad bears on the comb's underside -- the rest stop
    import parts as PT
    for k in PT.key_list():
        if PT.has_return_spring(k):
            out.append(sp(f"key return spring {k['id']}", f"lever {k['id']}", 'key return bar', 'compression', k=P.KRS_K,
                          preload=P.KRS_PRE, travel=round(PT.krs_top(k, 0.0)[0] - PT.krs_top(k, 1.0)[0], 2),
                          source='ред. 0.14b: params.KRS_PRE — params.KEY_RETURN_N на клавише самого длинного рычага (узел A)',
                          status='modeled', part=f"key return spring {k['id']}",
                          note='3,5×0,3 мм под рычагом на планке; упор покоя — буртик штока с резиновой прокладкой 0,5 мм под гребёнкой'))
    for s_ in (-1, +1):
        out.append(sp(f'pinch spring {s_:+d}', 'pinch roller shaft', f'carriage end plate {s_:+d}', 'extension', preload=P.PINCH_N,
                      source='ред. 0.14: прижим листа к валику — params.PINCH_N на конец оси', status='decided', part=f'pinch spring {s_:+d}',
                      note='2,4 мм, на внешней грани торцевой стенки: ось роликов к бобышке'))
    out.append(sp('ribbon vibrator return', 'ribbon vibrator', 'ribbon vibrator peg', 'extension', preload=LJ['ribbon']['F_N'], source='links.json ribbon.F_N (0,6 Н — сила подъёма)',
                  status='missing', part='ribbon vibrator spring', note='ред. 0.16e: деталь в модели: растяжения от перекладины вибратора к штырю на основании П-рамы'))
    out.append(sp('cycle stop latch spring', 'cycle stop latch', 'cycle stop latch post', 'torsion', preload=0.3, source='ред. 0.14: защёлка на своей стойке', status='decided',
                  part='cycle stop latch spring', note='ред. 0.16e: деталь в модели: кручения на оси защёлки'))
    out.append(sp('detent pawl return', 'detent pawl', 'detent pawl peg', 'extension', source='фиксатор позиции: клин уводит тяга; обратно?', status='missing',
                  part='detent pawl spring', note='ред. 0.16e: деталь в модели: растяжения от ползуна к штырю на основании П-рамы'))
    # rev. 0.17: springs of the parts built in 0.17
    out.append(sp('winding click spring', 'winding click', 'rear cheek right', 'torsion', preload=2.0, unit='N*mm',
                  source='ред. 0.17: собачка храповика завода', status='decided', part='winding click spring',
                  note='держит нос собачки в зубьях храповика'))
    # rev. 0.17: the escapement's switches (tools/model/escsw.py)
    for i in (1, 2):
        out.append(sp(f'finger guard spring {i}', 'finger guard', 'escapement bracket', 'compression', preload=0.3,
                      source='ред. 0.17: щиток пальца U', status='decided', part=f'finger guard spring {i}',
                      note='держит щиток вверху: его фаска выводит палец U против пружины пальца (0,15 Н)'))
    out.append(sp('W latch spring', 'W latch pawl', 'W wire bracket', 'torsion', preload=0.1,
                  source='ред. 0.17: собачка тяги Y', status='decided', part='W latch spring', note='опускает собачку на храповую планку'))
    out.append(sp('margin lock spring', 'margin lock bellcrank', 'escapement bracket', 'torsion', preload=0.2,
                  source='ред. 0.17: запор на правом поле', status='decided', part='margin lock spring', note='выдвигает штырь из упора полей'))
    out.append(sp('bell spring', 'bell lever', 'bell bracket', 'torsion', preload=0.3,
                  source='ред. 0.17: звонок', status='decided', part='bell spring', note='бросает молоточек на чашку'))
    out.append(sp('M coupling fork spring', 'M coupling fork', 'escapement bracket', 'compression', preload=0.4,
                  source='ред. 0.17: вилка втулки клина M', status='decided', part='M coupling fork spring',
                  note='прижимает вилку вниз; тросы A и Ab поднимают её на 1,1 мм'))
    out.append(sp('M sector spring', 'memory ratchet sector', 'escapement bracket', 'compression', preload=0.3,
                  source='ред. 0.17: подъёмный храповой сектор M', status='decided', part='M sector spring',
                  note='прижимает сектор головкой стержня к верхней плите; тросы R и Rb поднимают его на 1,6 мм'))
    out.append(sp('M coupling lever spring', 'M coupling lever', 'memory lever M', 'flat', preload=0.15,
                  source='ред. 0.17: рычажок клина M', status='decided', part='M coupling lever spring',
                  note='давит внутреннее плечо рычажка на буртик втулки: клин выведен'))
    out.append(sp('escapement stop finger spring', 'escapement stop finger pin', 'escapement stop', 'flat', preload=0.15,
                  source='ред. 0.17: палец U', status='decided', part='escapement stop finger spring',
                  note='проволочная, вводит палец U в зубья, когда щиток опущен'))
    return out


# rev. 0.16g: what each torsion or flat spring presses its part 'a' against at rest -- the stage-1 check applies its
# preload there as the contact force, a torque about the coil's axis (stage1.torsion_loads). Springs not listed (the
# flexible pawls that are their own spring, the springs inside links, the spirals, the governor's leaves at no preload)
# are not applied.
PRESSES = {
    'hammer spring': 'hammer sear',
    'hammer sear spring': 'hammer collar',
    'memory pawl spring B': 'memory sector B', 'memory pawl spring C': 'memory sleeve C', 'memory pawl spring H': 'H sleeve',
    'sector return spring B': 'memory pawl B', 'sector return spring C': 'memory pawl C', 'sector return spring H': 'H pawl',
    'line space pawl spring': 'carriage end plate -1',   # its shield is printed with the plate (0.16d)
    'back pawl spring': 'back pawl guard',
    'memory lever M return spring': 'memory zero stop',
    'M coupling lever spring': 'M coupling sleeve',              # rev. 0.17: the lever's inner end on the sleeve's flange
    'memory holding pawl spring': 'memory ratchet sector',
    'carriage release key spring': 'carriage release bracket',   # rev. 0.16h: on the rest lug under the sheath stop
    'winding click spring': 'winding ratchet',                   # rev. 0.17
    'escapement stop finger spring': 'escapement stop finger pin',
}


def main():
    path = os.path.join(U.DATA, 'springs.json')
    old = {}
    if os.path.exists(path):
        old = {s['name']: s for s in json.load(open(path))['springs']}
    out = build()
    for s in out:
        o = old.get(s['name'])
        if o:
            for k in ('points', 'note'):
                if o.get(k) and o.get('manual'):
                    s[k] = o[k]
            if o.get('status') == 'calculated' and s['k'] is None and (s['preload'] is None or s['status'] == 'missing'):     # rev. 0.14: node H
                for k in ('preload', 'status', 'source'):
                    s[k] = o[k]
                tail = 'число расчётное, уточнить на стенде'        # rev. 0.16e: node H's mark on the note; the note itself is this list's
                if tail in (o.get('note') or '') and tail not in (s['note'] or ''):
                    s['note'] = (s['note'] + ' · ' if s['note'] else '') + tail
    for s in out:
        if s.get('part') in PRESSES:
            s['presses'] = PRESSES[s['part']]
    json.dump(dict(version=1, model_revision='0.14', springs=out), open(path, 'w'), ensure_ascii=False, indent=1)
    from collections import Counter
    print(len(out), Counter(s['status'] for s in out))


if __name__ == '__main__':
    main()
