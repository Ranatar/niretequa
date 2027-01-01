"""Stage 1, manual marking (spec §4.4) written as rules over whole part names, groups and BOM ids -- never over pieces of
names (trap 10). Each rule gives the joint the document intends, its fastener, status and a reference. A rule only
applies to pairs that do not move against each other in the model ('planar_rest' after step C).

Statuses: 'described' -- the document says how it is held (or says that the fastening exists but is not listed);
'missing' -- the document says nothing; the note gives what is usually done."""
import re

R14 = 'main.tex §«Физические проверки», «Крепёж» (ред. 0.14)'
R16F = 'main.tex §«Крепёж» (ред. 0.16b)'
R15 = 'main.tex §«Высота техты» (ред. 0.15)'
FRAME_NOTE = ('main.tex §«Перечень покупного»: «Пружины, крепёж рамы и стыков … в перечень не входят» — крепёж задуман, '
              'но не назван и не построен')


def _bom(p):
    return p['bom'] or ''


def rule(pa, pb):
    """-> dict(type, fastener, status, doc, note) or None."""
    a, b = pa['name'], pb['name']
    ga, gb = pa['group'], pb['group']
    ba, bb = _bom(pa), _bom(pb)
    both = {a, b}
    # --- rev. 0.18e: joints the registry took for fixed ones wanting a screw (main.tex, «Что нового в редакции 0.18e»)
    R18E = 'main.tex §«Что нового в редакции 0.18e»'
    if both == {'frame back', 'escapement shaft'}:
        return dict(type='contact_only', fastener=None, status='described', doc=R18E, override=True,
                    note='нижний торец вала спуска на верхней грани заднего профиля: упор вала вдоль оси; вал вращается в кронштейне (ред. 0.18e)')
    if both == {'cycle trip lever', 'cycle trip post'}:
        return dict(type='contact_only', fastener=None, status='described', doc=R18E, override=True,
                    note='качалка спуска поворачивается на штифте в стойке, щёки стойки держат её вдоль оси (ред. 0.18e)')
    if any(n.startswith('read slide pulley pin') for n in both) and any(n.startswith('read slide pulley ') and 'pin' not in n for n in both):
        return dict(type='revolute', fastener=None, status='described', doc=R18E, override=True, note='ролик троса вращается на своей оси (ред. 0.18e)')
    if both == {'read rocker bracket', 'read rocker axle'}:
        return dict(type='rigid', fastener='press', status='described', doc=R18E, override=True,
                    note='ось коромысла чтения запрессована в стойку; коромысло качается на ней (ред. 0.18e)')
    if both == {'carriage release bracket', 'carriage release axle'}:
        return dict(type='rigid', fastener='press', status='described', doc=R18E, override=True,
                    note='ось клавиши освобождения запрессована в щёки кронштейна; клавиша качается на ней (ред. 0.18e)')
    if both == {'line space guide', 'return lever pivot'}:
        return dict(type='rigid', fastener='E-clip', status='described', doc=R18E, override=True,
                    note='ось рычага возврата в отверстии кронштейна направляющей, по обе стороны стопорные кольца (ред. 0.18e)')
    if both == {'line space ratchet', 'feed roller shaft end'}:
        return dict(type='rigid', fastener='press', status='described', doc=R18E, override=True,
                    note='храповик посажен на лыску вала D-образным отверстием с натягом: для установочного винта диск толщиной 2 мм мал (ред. 0.18e)')
    if both in ({'line space pinion', 'line space ratchet'}, {'line space ratchet', 'line space pawl'}, {'shift detent wheel', 'shift rocker'}):
        return dict(type='contact_only', fastener=None, status='described', doc=R18E, override=True,
                    note='соседние детали на валу валика: одна свободна на валу (шестерня, качалка), другая на нём закреплена; '
                         'касание торцами или собачки о зубья (ред. 0.18e)')
    if both == {'line space pinion', 'line space rack'}:
        return dict(type='contact_only', fastener=None, status='described', doc=R18E, override=True, note='зацепление рейки и шестерни m1 (ред. 0.18e)')
    if both == {'O wire clip', 'W follower axis'}:
        return dict(type='contact_only', fastener=None, status='described', doc=R18E, override=True,
                    note='ось повторителей проходит сквозь хомут; хомут привинчен к гребёнке клавиш винтом М2 (ред. 0.18e)')
    if both == {'memory pawl lifter', 'memory pawl shaft'}:
        return dict(type='revolute', fastener=None, status='described', doc=R18E, override=True,
                    note='подъёмник свободно на оси собачек: его поворачивает трос сброса (ред. 0.18e)')
    # rev. 0.26: the selection unit's bails on their rods; the cords' pulleys between a boss and an E-clip; tubes loose on their axles
    R26 = 'main.tex §«Коромысла выбора» (ред. 0.26)'
    if any('bail rod' in n for n in both) and any(n.endswith('drive bail') for n in both):
        return dict(type='rigid', fastener='press', status='described', doc=R26, override=True, note='пруток запрессован в ведущую планку (ред. 0.26)')
    _pul = [n for n in both if re.match(r'read pulley [ACD] ', n)]
    if _pul:
        if any(n.startswith('read pulley pin') for n in both):
            return dict(type='revolute', fastener=None, status='described', doc=R26, override=True, note='ролик вращается на своей оси')
        if any(n.startswith(('reading cord', 'reading head', 'read pulley clip')) for n in both):
            return dict(type='contact_only', fastener=None, status='described', doc=R26, override=True, note='осевой упор ролика: бобышка стенки или стопорное кольцо (ред. 0.26)')
    if any(n.startswith(('esc follower spacer', 'return rocker spacer')) for n in both):
        return dict(type='contact_only', fastener=None, status='described', doc=R26, override=True, note='дистанционная трубка свободно на оси (ред. 0.26)')
    if both == {'rotate tape idler', 'rotate tape idler clip'}:
        return dict(type='contact_only', fastener=None, status='described', doc=R26, override=True, note='осевой упор ролика (ред. 0.26)')
    # rev. 0.24a: the drive of the shift carrier in its barrel (heightblock.DRV)
    R24A = 'main.tex §«Высота техты», «Как опускается лист» (ред. 0.24a)'
    if 'H drive cup' in both and both & {'H carrier', 'H carrier rod'}:
        return dict(type='prismatic', fastener=None, status='described', doc=R24A, override=True, note='стакан ходит в стволе каретки сдвига вслед за тросом O (ред. 0.24a)')
    if both == {'H drive clip', 'H carrier'}:
        return dict(type='rigid', fastener='seat', status='described', doc=R24A, override=True, note='скоба в пазу ствола, прут каретки проходит сквозь неё и запирает (ред. 0.24a)')
    if both == {'H drive cup', 'H wire ferrule O'}:
        return dict(type='rigid', fastener='seat', status='described', doc=R24A, override=True, note='наконечник троса O в стакане, прижат натяжением троса (ред. 0.24a)')
    if both == {'H drive clip', 'H wire ferrule S'}:
        return dict(type='rigid', fastener='seat', status='described', doc=R24A, override=True, note='наконечник троса сдвига перед скобой, прижат натяжением троса (ред. 0.24a)')
    if both == {'H drive clip', 'H carrier rod'}:
        return dict(type='prismatic', fastener=None, status='described', doc=R24A, override=True, note='скоба ходит с кареткой по пруту (ред. 0.24a)')
    if both == {'H drive cup', 'H drive clip'} or ('H wire ferrule S' in both and both & {'H drive cup', 'H carrier', 'H wire ferrule O'}):
        return dict(type='contact_only', fastener=None, status='described', doc=R24A, override=True, note='в покое стакан стоит на скобе, с тросом уходит от неё (ред. 0.24a)')
    # rev. 0.24: what holds the ends of the clock springs (parts.clock_hooks, carriage_motor)
    R24 = 'main.tex §«Двигатель», концы заводных пружин (ред. 0.24)'
    if any('arbor hub pin' in n for n in both) and any(n.endswith(('arbor', 'arbor hub')) for n in both):
        return dict(type='rigid', fastener='pin', status='described', doc=R24, override=True, note='сквозной штифт 3 мм: втулка на оси барабана (ред. 0.24)')
    if any(n.endswith('arbor hub') for n in both) and both & {'rear arbor', 'barrel arbor'}:
        return dict(type='rigid', fastener='pin', status='described', doc=R24, override=True, note='втулка на оси барабана, два сквозных штифта 3 мм (ред. 0.24)')
    if any('wall hook pin' in n for n in both) and both & {'spring barrel', 'rear barrel'}:
        return dict(type='rigid', fastener='press', status='described', doc=R24, override=True, note='штифт наружного конца пружины запрессован в стенку барабана (ред. 0.24)')
    if both in ({'carriage motor arbor pin', 'carriage motor arbor'}, {'carriage motor wall pin', 'carriage motor barrel'}):
        return dict(type='rigid', fastener='press', status='described', doc=R24, override=True, note='штифт конца пружины двигателя каретки, запрессован (ред. 0.24)')
    # rev. 0.19: the rear barrel, the chain between the arbors, the crank's pair
    R19 = 'main.tex §«Двигатель», второй барабан (ред. 0.19)'
    if 'winding chain' in both:
        return dict(type='flex', fastener=None, status='described', doc=R19, override=True, note='роликовая цепь 05B на звёздочках осей двух барабанов (ред. 0.19)')
    if any(n.startswith('chain wheel pin') for n in both) and any(n.endswith('arbor') or n in ('chain wheel front', 'chain wheel rear') for n in both):
        return dict(type='rigid', fastener='pin', status='described', doc=R19, override=True, note='штифт 3×31,6 сквозь ступицу звёздочки и ось (ред. 0.19)')
    if any(n in ('chain wheel front', 'chain wheel rear') for n in both) and any(n in ('barrel arbor', 'rear arbor') for n in both):
        return dict(type='rigid', fastener='pin', status='described', doc=R19, override=True, note='звёздочка на оси барабана, сквозной штифт 3 мм (ред. 0.19)')
    if both & {'rear arbor', 'barrel arbor'} and any(n.startswith('barrel arbor clip') for n in both):
        return dict(type='rigid', fastener='E-clip', status='described', doc=R19, override=True, note='стопорная шайба в канавке оси барабана (ред. 0.19)')
    if both == {'winding crank clip', 'winding crank axle'}:
        return dict(type='rigid', fastener='E-clip', status='described', doc=R19, override=True, note='стопорная шайба в канавке оси ручки (ред. 0.19)')
    if both == {'winding pinion', 'winding crank axle'}:
        return dict(type='rigid', fastener='press', status='described', doc=R19, override=True, note='шестерня завода напрессована на ось ручки (ред. 0.19)')
    if both == {'winding crank', 'winding crank axle'}:
        return dict(type='rigid', fastener='screw M3 + insert', status='described', doc=R19, override=True, note='ручка на оси, установочный винт М3 (ред. 0.19)')
    if 'rear arbor' in both and both & {'rear cheek left', 'rear cheek right', 'rear barrel', 'rear barrel lid', 'winding gear', 'winding ratchet'}:
        return dict(type='revolute', fastener=None, status='described', doc=R19, override=True,
                    note='ось заднего барабана вращается в щеках, барабан с колесом завода — на ней (ред. 0.19)')
    if 'barrel arbor sleeve' in both:
        return dict(type='contact_only', fastener=None, status='described', doc=R19, override=True, note='втулка свободно на оси между щекой и звёздочкой (ред. 0.19)')
    if 'winding crank axle' in both and both & {'rear cheek right', 'case right wall 2', 'case right wall 2 inlay'}:
        return dict(type='revolute', fastener=None, status='described', doc=R19, override=True, note='ось ручки вращается в правой щеке заднего барабана; стенка корпуса её не касается (ред. 0.19)')
    if any(n.startswith('rear cheek') for n in both) and any(n.startswith('beam') for n in both):
        return dict(type='rigid', fastener='screw M5 + T-nut', status='described', doc=R19, override=True, note='щека заднего барабана на балке или её стойке: М5 в паз (ред. 0.19)')
    if both == {'rear barrel', 'winding gear'}:
        return dict(type='rigid', fastener='screw M3', status='described', doc=R19, override=True, note='дно барабана к колесу завода: шесть винтов М3 изнутри в резьбу колеса (ред. 0.19)')
    if both == {'rear barrel', 'rear barrel lid'}:
        return dict(type='rigid', fastener='screw M2', status='described', doc=R19, override=True, note='крышка заднего барабана: шесть саморезов М2 (ред. 0.19)')
    if any(n.startswith('carriage post ') for n in both) and any(n.startswith('carriage rod ') for n in both):
        return dict(type='rigid', fastener='screw M4', status='described', doc=R18E, override=True,
                    note='пруток каретки торцом в стойку: винт М4 с низкой головкой снаружи сквозь стойку в резьбу торца прутка, '
                         'под головкой увеличенная шайба на кромках паза (ред. 0.18e)')
    # --- rev. 0.18: the joints left open since 0.17 (main.tex, «Что нового в редакции 0.18»)
    R18 = 'main.tex §«Что нового в редакции 0.18»'
    if both == {'stop selector lever', 'stop selector pin'}:
        return dict(type='revolute', fastener=None, status='described', doc=R18,
                    note='рычаг N вращается на оси, ось запрессована в щёки кронштейна, щёки держат рычаг вдоль оси (ред. 0.18)')
    if both == {'bell lever', 'bell axle'}:
        return dict(type='revolute', fastener=None, status='described', doc=R18,
                    note='рычаг звонка на оси: снизу стойка кронштейна, сверху пружина и стопорное кольцо (ред. 0.18)')
    if both == {'bell lever', 'bell bracket'}:
        return dict(type='contact_only', fastener=None, status='described', doc=R18, note='рычаг звонка лежит на торце стойки оси (ред. 0.18)')
    if both in ({'bell lever', 'bell finger'}, {'bell lever', 'bell finger pin'}):
        return dict(type='revolute', fastener=None, status='described', doc=R18,
                    note='палец звонка со штифтом поворачивается в отверстии рычага: складывается при возврате каретки, '
                         'пружина возвращает его на упор (ред. 0.18)')
    if both == {'bell lever', 'bell finger tab'}:
        return dict(type='contact_only', fastener=None, status='described', doc=R18,
                    note='ушко пальца лежит на рычаге и стоит на его упоре (ред. 0.18)')
    if both in ({'bell axle clip', 'bell axle'},):
        return dict(type='rigid', fastener='E-clip', status='described', doc=R18, note='стопорное кольцо в канавке оси (ред. 0.18)')
    if 'bell axle clip' in both:
        return dict(type='contact_only', fastener=None, status='described', doc=R18, note='стопорное кольцо над пружиной рычага (ред. 0.18)')
    if both == {'memory lever M', 'memory holding pawl'}:
        return dict(type='revolute', fastener=None, status='described', doc=R18,
                    note='собачка удержания вращается на печатной оси рычага M, снизу её держит расклёпанная головка оси (ред. 0.18)')
    if both == {'memory holding pawl', 'memory holding pawl stake'}:
        return dict(type='contact_only', fastener=None, status='described', doc=R18,
                    note='расклёпанная головка оси держит собачку снизу (ред. 0.18)')
    if both == {'memory lever M', 'memory holding pawl stake'}:
        return dict(type='rigid', fastener='rivet', status='described', doc=R18,
                    note='головка — расклёпанный конец печатной оси рычага M (ред. 0.18)')
    if 'winding click' in both and both & {'winding ratchet', 'winding gear'}:
        return dict(type='contact_only', fastener=None, status='described', doc=R18,
                    note='собачка завода на своей оси заходит в зубья храповика; колесо завода вращается рядом (ред. 0.18)')
    if both == {'backspace arm K', 'bksp link'}:
        return dict(type='revolute', fastener=None, status='described', doc=R18,
                    note='шаровой наконечник тяги на шаровом пальце рычага K (ред. 0.18)')
    # --- rev. 0.16h: the axial stops -- spacer tubes and shim washers are loose on their shaft or pin: they turn on it and
    # bear on their neighbours end to end
    AX = ('escapement shaft spacer', 'escapement shim K-B', 'escapement shim B-wheel', 'hammer sear spacer', 'line space pinion spacer',
          'escapement shim wheel-U', 'escapement shim U-M', 'return lever spacer')
    CLIPS = {'back pawl clip': 'back lever B', 'hammer sear clip': 'hammer sear pin', 'line space pawl clip': 'line space pawl pin',
             'return lever clip': 'return lever pivot', 'return lever pivot clip': 'return lever pivot'}
    cl_ = [n for n in both if n in CLIPS]
    if cl_ and (both - {cl_[0]}) != {CLIPS[cl_[0]]}:
        return dict(type='contact_only', fastener=None, status='described', doc='main.tex §«Что нового в редакции 0.16h»',
                    note='стопорное кольцо держит деталь вдоль оси, торец о торец (ред. 0.16h)')
    # --- rev. 0.16i: parts that were held by friction only (see main.tex, 'What is new in 0.16i')
    R16I = 'main.tex §«Что нового в редакции 0.16i»'
    if both == {'hammer', 'hammer axle'}:
        return dict(type='rigid', fastener='press', status='described', doc=R16I, note='ось запрессована в молоток и вращается в стойке (ред. 0.16i: была «касание»)')
    if both == {'U-frame arm and hammer post', 'hammer axle'}:
        import params as P_
        return dict(type='revolute', fastener=None, status='described', doc=R16I, override=True,
                    axis=dict(p=[0.0, float(P_.HAMMER_PIVOT[0]), float(P_.HAMMER_PIVOT[1])], d=[1.0, 0.0, 0.0]),
                    note='ось молотка вращается в отверстиях стойки (ред. 0.16i: в модели ось теперь поворачивается вместе с молотком)')
    if both == {'hammer axle', 'hammer collar'}:
        return dict(type='rigid', fastener='pin', status='described', doc=R16I, note='втулка молотка на оси на поперечном штифте (ред. 0.16i: была «шарнир»)')
    if both == {'O rod A pin', 'O rod A rear'}:
        return dict(type='rigid', fastener='press', status='described', doc=R16I, note='штифт запрессован в заднюю половину тяги A сквозь паз швеллера (ред. 0.16i)')
    if both == {'O rod A pin', 'O rod A front'}:
        return dict(type='prismatic', fastener=None, status='described', doc=R16I, note='штифт задней половины ходит в пазу стенки швеллера (ред. 0.16i)')
    if both == {'O rod A rear', 'O rod A front'}:
        return dict(type='prismatic', fastener=None, status='described', doc=R16I,
                    note='задняя половина тяги A ходит в швеллере передней, заклёпка в пазу стенки держит поджатие пружины (ред. 0.16i)')
    if both == {'escapement stop finger', 'escapement stop finger cap'}:
        return dict(type='rigid', fastener='pin', status='described', doc=R16I, note='стальная накладка на ползуне пальца U на штифте (ред. 0.16i)')
    if 'escapement stop finger cap pin' in both and both & {'escapement stop finger', 'escapement stop finger cap'}:
        return dict(type='rigid', fastener='press', status='described', doc=R16I, note='штифт запрессован сквозь накладку в ползун (ред. 0.16i)')
    if 'ribbon link rivet' in both and both & {'ribbon link', 'ribbon vibrator'}:
        return dict(type='rigid', fastener='rivet', status='described', doc=R16I, note='заклёпка Ø1,2: тяга к перекладине вибратора (ред. 0.16i)')
    if both == {'ribbon link', 'ribbon vibrator'}:
        return dict(type='rigid', fastener='rivet', status='described', doc=R16I, note='тяга приклёпана к перекладине вибратора (ред. 0.16i)')
    if any(n.startswith('ribbon vibrator guide pin') for n in both):
        if 'U-frame base' in both:
            return dict(type='rigid', fastener='press', status='described', doc=R16I, note='штырь запрессован в основание П-рамы (ред. 0.16i)')
        if 'ribbon vibrator' in both:
            return dict(type='cylindrical', fastener=None, status='described', doc=R16I, note='втулка перекладины вибратора ходит по штырю (ред. 0.16i)')
    if 'row detent roller axle' in both:
        if 'row detent wedge' in both:
            return dict(type='rigid', fastener='rivet', status='described', doc=R16I, note='ось ролика заклёпана в хвосте клина (ред. 0.16i)')
        if 'row detent roller' in both:
            return dict(type='revolute', fastener=None, status='described', doc=R16I, note='ролик на оси, головка держит его вдоль оси (ред. 0.16i)')
    if both == {'detent pawl', 'detent pawl guide'}:
        return dict(type='prismatic', fastener=None, status='described', doc=R16I, note='ползун фиксатора под планками направляющей; перемычка — упор покоя (ред. 0.16i)')
    if both == {'detent link', 'detent link guide'}:
        return dict(type='prismatic', fastener=None, status='described', doc=R16I, note='язык тяги фиксаторов в канале направляющей (ред. 0.16i)')
    if both == {'line space pinion', 'line space pawl'}:
        return dict(type='contact_only', fastener=None, status='described', doc='main.tex §«Что нового в редакции 0.16h»',
                    note='ступица собачки упирается в шестерню торцом: собачка поворачивается на своей оси (ред. 0.16h)')
    if both == {'carriage end plate -1', 'line space pawl'}:
        return dict(type='contact_only', fastener=None, status='described', doc='main.tex §«Что нового в редакции 0.16h»',
                    note='собачка у стенки каретки: касание, не опора (ред. 0.16h)')
    ax_ = [n for n in both if n in AX]
    if ax_:
        o = (both - {ax_[0]}) or {ax_[0]}
        o = next(iter(o))
        if o in ('escapement shaft', 'hammer sear pin', 'feed roller shaft end', 'escapement wheel and pinion', 'return lever pivot'):
            return dict(type='cylindrical', fastener=None, status='described', doc='main.tex §«Что нового в редакции 0.16h»',
                        note='втулка или шайба свободно на оси (ред. 0.16h)')
        return dict(type='contact_only', fastener=None, status='described', doc='main.tex §«Что нового в редакции 0.16h»',
                    note='осевой упор: торец о торец (ред. 0.16h)')
    # --- rev. 0.16b: joints that are not screwed by nature (fasteners.py builds the screws of all the others)
    if 'bowden_end' in (ba, bb) or 'cable_end' in (ba, bb):
        return dict(type='rigid', fastener='seat', status='described', doc=R16F,
                    note='наконечник оболочки (троса) в гнезде: в гнездо его прижимает натяжение троса (ред. 0.16b)')
    if 'line space selector' in both and 'line space guide' in both:
        return dict(type='rigid', fastener='snap', status='described', doc='main.tex §«Межстрочный интервал»',
                    note='упор интервала — колодочка на штырьке в одном из четырёх отверстий направляющей, переставляется рукой (ред. 0.18)')
    if any(n.startswith('margin stop') for n in both) and ({'carriage rack', 'margin strip'} & both):
        return dict(type='rigid', fastener='snap', status='described', doc='main.tex §«Рычаг возврата», упоры полей',
                    note='упор поля — печатная защёлка: охватывает рейку и встаёт на зуб, переставляется рукой (ред. 0.11)')
    if any(n.startswith('carriage bushing') for n in both) and any(n.startswith('carriage end plate') for n in both):
        return dict(type='rigid', fastener='press', status='described', doc=R14, note='LM8UU запрессован в торцевую стенку (ред. 0.14)')
    if 'barrel arbor' in both and any(n.startswith('motor cheek') for n in both):
        return dict(type='revolute', fastener=None, status='described', doc=R16F,
                    note='ось переднего барабана вращается в щеках: её ведёт цепь от заднего (ред. 0.16b, 0.19)')
    # rev. 0.16f: the carriage motor (parts.carriage_motor): the barrel and its snail turn on the arbor as the carriage
    # moves; the arbor turns only to set the preload (the ratchet on its spline, the click on the bracket holds it)
    CMR = 'main.tex §«Что нового в редакции 0.16f», двигатель каретки'
    if 'carriage motor barrel' in both and ({'carriage motor arbor', 'carriage motor bracket'} & both):
        return dict(type='revolute', fastener=None, status='described', doc=CMR,
                    note='барабан вращается на оси и опирается торцом на поясок кронштейна (ред. 0.16f)')
    if both == {'carriage motor arbor', 'carriage motor snail'}:
        return dict(type='revolute', fastener=None, status='described', doc=CMR, note='улитка — крышка барабана, вращается с ним на оси (ред. 0.16f)')
    if both == {'carriage motor barrel', 'carriage motor snail'}:
        return dict(type='rigid', fastener='snap', status='described', doc=CMR, note='улитка защёлкнута на барабан как крышка (ред. 0.16f)')
    if both == {'carriage motor arbor', 'carriage motor bracket'}:
        return dict(type='revolute', fastener=None, status='described', doc=CMR,
                    note='ось поворачивают ключом, чтобы поставить натяг; держит её храповик, собачка — гибкий язычок кронштейна (ред. 0.16f)')
    if both == {'carriage motor arbor', 'carriage motor ratchet'}:
        return dict(type='rigid', fastener='spline', status='described', doc=CMR, note='храповик на шлице оси (ред. 0.16f)')
    if both == {'carriage motor bracket', 'carriage motor ratchet'}:
        return dict(type='revolute', fastener=None, status='described', doc=CMR,
                    note='храповик поворачивается с осью под кронштейном; гибкий язычок кронштейна — его собачка (ред. 0.16f)')
    if both in ({'carriage motor arbor clip', 'carriage motor snail'}, {'carriage motor pulley clip', 'carriage motor pulley'},
                {'carriage motor pulley spacer', 'carriage motor pulley'}, {'carriage motor pulley spacer', 'carriage motor bracket'}):
        return dict(type='contact_only', fastener=None, status='described', doc=CMR,
                    note='осевой упор: торец о торец, вращению не мешает (ред. 0.16f)')
    if both == {'carriage motor pulley spacer', 'carriage motor pulley pin'}:
        return dict(type='revolute', fastener=None, status='described', doc=CMR, note='втулка свободно надета на ось ролика (ред. 0.16f)')
    if both == {'carriage motor pulley pin', 'carriage motor pulley'}:
        return dict(type='revolute', fastener=None, status='described', doc=CMR, note='ролик на подшипнике вращается на оси (ред. 0.16f)')
    if any(n.startswith('carriage motor cord') for n in both):
        return dict(type='flex', fastener=None, status='described', doc=CMR, note='шнур на улитке и ролике (ред. 0.16f)')
    if both == {'winding gear', 'winding pinion'}:
        return dict(type='gear', fastener=None, status='described', doc=R16F, note='пара завода в зацеплении (ред. 0.16b)')
    if both == {'line space pawl', 'line space pawl pin'}:
        return dict(type='revolute', fastener=None, status='described', doc=R16F, note='собачка перевода строки качается на своём штифте (ред. 0.16)')
    if (ba.startswith('608') or bb.startswith('608')) or ba.startswith('MR') or bb.startswith('MR'):
        return dict(type='rigid', fastener='press', status='described', doc=R16F, note='подшипник запрессован в гнездо (ред. 0.16b)')
    if 'font ring' in both and any(n.startswith('code comb') for n in both):
        return dict(type='rigid', fastener='via', status='described', doc=R16F,
                    note='гребёнка на двух штифтах с натягом, штифты запрессованы в пояс кольца (ред. 0.16b)')
    if 'governor brake pad' in both and 'governor brake plate' in both:
        return dict(type='rigid', fastener='glue', status='described', doc='main.tex §«Без клея»',
                    note='войлочное кольцо наклеено на тормозную шайбу — единственный клей в машинке (ред. 0.16b)')
    if 'governor arbor' in both:
        if 'governor sliding collar' in both:
            return dict(type='cylindrical', fastener=None, status='described', doc=R16F,
                        note='скользящая муфта ходит по оси регулятора: её ведут грузики (ред. 0.16b)')
        if 'governor fixed collar' in both:
            return dict(type='rigid', fastener='solder', status='described', doc=R16F, note='неподвижная муфта напаяна на ось (ред. 0.16b)')
        if 'governor flywheel' in both:
            return dict(type='rigid', fastener='press', status='described', doc=R16F, note='маховик напрессован на ось (ред. 0.16b)')
    if 'reading arm pin' in both and 'reading arm nut' in both:
        return dict(type='rigid', fastener='thread M4', status='modeled', doc=R16F, note='гайка (шестигранная стойка М4×30) на резьбовом конце оси (ред. 0.16, 0.18h)')
    if 'reading stem and arm' in both and ({'reading arm nut', 'reading arm pin', 'reading post'} & both):
        return dict(type='rigid', fastener='via', status='modeled', doc=R16F,
                    note='кронштейн головки зажат гайкой на оси стойки и стоит на фиксирующем штифте (ред. 0.16)')
    if any(n.startswith('read slide') and n.endswith('guides') for n in both) and 'read slide stops' in both:
        return dict(type='rigid', fastener='press', status='described', doc=R16F, note='прутки направляющих запрессованы в колодку (ред. 0.16b)')
    if 'paper tube' in both and any(n.startswith('carriage end plate') for n in both):
        return dict(type='rigid', fastener='seat', status='described', doc=R16F,
                    note='труба бумаги концами в гнёздах торцевых стенок, зажата между ними: стенки стянуты рейкой, валиком и прутками (ред. 0.16b)')
    if 'H bracket' in both and 'H slide H guides' in both:
        return dict(type='rigid', fastener='press', status='described', doc=R16F, note='прутки направляющих запрессованы в кронштейн (ред. 0.16b)')
    if 'row detent wedge' in both and 'row detent roller' in both:
        return dict(type='contact_only', fastener=None, status='described', doc=R16F, note='торец ролика о клин; ролик на своей оси (ред. 0.16i)')
    if 'bksp rocker' in both and 'bksp link' in both:
        return dict(type='revolute', fastener=None, status='described', doc=R16F, note='шаровой наконечник тяги на пальце качалки (ред. 0.16b)')
    if both == {'hammer trip link', 'hammer cocking rod'}:
        return dict(type='rigid', fastener='thread M3', status='described', doc=R16F,
                    note='толкатель взвода ввёрнут в тягу: резьба М3 на нижнем конце прутка 3 мм, контргайка (ред. 0.16b)')
    # --- rev. 0.14: the base plate and the supports added after stage 1 (tools/model/supports.py)
    _isb = lambda n: n == 'base plate' or n.startswith('base plate ')        # rev. 0.18e: the nine tiles
    if _isb(a) and _isb(b):
        return dict(type='rigid', fastener='dovetail', status='modeled', doc='tools/model/supports.py (ред. 0.18e)',
                    note='части основания: ласточкины хвосты, напечатанные с ними (зазор 0,2 мм); каждую держат винты М5 к профилю')
    if _isb(a) or _isb(b):
        o = b if _isb(a) else a
        if o.startswith('frame '):
            return dict(type='rigid', fastener='screw M5 + T-nut', status='described', doc=R14,
                        note='основание к профилю 2020: винты М5 снизу в Т-гайки нижнего паза')
        po = pb if _isb(a) else pa
        if 'к основанию —' in (po.get('note') or ''):
            m2 = 'М2×8' in po['note']
            st_ = 'самореза' in po['note']
            return dict(type='rigid', fastener='screw self-tapping 2.2' if st_ else ('screw M2' if m2 else 'screw M3 + insert'), status='described',
                        doc='tools/model/feet.py (ред. 0.16b)',
                        note=('деталь на основании: два самореза 2,2×8 для пластика снизу прямо в деталь' if st_ else
                              'деталь на основании: винт М2×8 потайной снизу во вставку М2×4' if m2 else
                              'деталь на основании: винты М3×8 потайные снизу сквозь основание во вставки М3×4') + '; отверстия построены')
        if po.get('kind') == 'print':                  # rev. 0.16b: feet.py found no room for a screw
            return dict(type='rigid', fastener='screw M3 + insert', status='missing', doc='tools/model/feet.py (ред. 0.16b)',
                        note='деталь на основании без своего винта: места под вставку и лапку нет (feet.py)')
        return dict(type='rigid', fastener='screw M3 + insert', status='described', doc=R14,
                    note='деталь на основании: винт М3 снизу во вставку (основание к профилю — М5 с Т-гайками)')
    if any(n.startswith(('tier shaft clip', 'idle shaft clip')) for n in both):          # rev. 0.27: on a turning shaft: against the post beside it
        if any(n in ('tier shaft', 'idle shaft') for n in both):
            return dict(type='rigid', fastener='E-clip', status='described', doc='shiftdrive.py (ред. 0.27)', override=True, note='стопорное кольцо DIN 6799 в канавке вала')
        return dict(type='contact_only', status='described', doc='shiftdrive.py (ред. 0.27)', override=True, note='стопорное кольцо вала у щеки стойки')
    if any('clip' in n and _bom(pp).startswith('eclip') for n, pp in ((a, pa), (b, pb))):
        return dict(type='rigid', fastener='E-clip', status='described', doc=R14, note='стопорное кольцо DIN 6799 в канавке')
    # --- rev. 0.16b: parts made separate so that the machine can be put together (main.tex, «Порядок сборки»)
    R16B = 'main.tex §«Сборочные листы», «Порядок сборки» (ред. 0.16b)'
    # --- rev. 0.16b: the lever keeper on the pivot brackets; the code plate on its lever (M2 at the key, parts.py)
    if {a, b} in ({'lever keeper', 'pivot bracket -148'}, {'lever keeper', 'pivot bracket +148'}):
        return dict(type='rigid', fastener='screw M3', status='described', doc=R16B,
                    note='прижимная планка рычагов на кронштейне оси, винт М3 (ред. 0.16b)')
    # --- rev. 0.16b: glue taken out of the machine
    if any(n.startswith('lever lap pin ') for n in both) and any(n.startswith('lever ') and not n.startswith('lever lap pin') for n in both):
        return dict(type='rigid', fastener='press', status='described', doc=R16B,
                    note='штифт 2×3 поперёк нахлёста рычага, печатаемого из двух частей: в натяг, заподлицо с гранями (ред. 0.16b)')
    if any(n.startswith('governor leaf spring') for n in both) and (any(n.startswith('governor weight') for n in both) or
                                                                   any(n.endswith(' collar') and n.startswith('governor') for n in both)):
        return dict(type='rigid', fastener='solder', status='described', doc=R16B,
                    note='плоская пружина регулятора впаяна в латунную муфту, грузик напаян на её конец (ред. 0.16b)')
    if both == {'key comb tab 0', 'key comb'}:
        return dict(type='rigid', fastener='screw M2', status='described', doc=R16B,
                    note='средняя лапка под стыком половин гребёнки клавиш, по винту М2 в каждую (ред. 0.16b)')
    if both == {'key comb tab 0', 'comb bridge'}:
        return dict(type='rigid', fastener='screw M3', status='described', doc=R16B,
                    note='средняя лапка гребёнки клавиш на брусе, винт М3 (ред. 0.16b)')
    if both == {'selector comb splice', 'selector comb'}:
        return dict(type='rigid', fastener='screw M2', status='described', doc=R16B,
                    note='накладка на стык половин гребёнки тяг выбора, по два винта М2 в каждую половину (ред. 0.16b)')
    if both == {'return lever grip', 'return lever'}:
        return dict(type='rigid', fastener='screw M3 + insert', status='described', doc=R16B,
                    note='грибок на конце руки: винт М3 сверху сквозь руку во вставку в нижней половине грибка (ред. 0.16b)')
    if any(n.endswith(' drive bellcrank post') for n in both) and 'U-frame base' in both:
        return dict(type='rigid', fastener='screw M2', status='described', doc=R16B,
                    note='стойки оси качалки на плите рамы U (ред. 0.16b)')
    if any(n.endswith(' drive bellcrank post') for n in both) and any(n.endswith(' drive bellcrank axle') for n in both):
        return dict(type='rigid', fastener='press', status='described', doc=R16B,
                    note='ось качалки в стойках с натягом (ред. 0.16b)')
    if both == {'cam rod guide', 'cycle bearing block 171'}:
        return dict(type='rigid', fastener='screw M3', status='described', doc=R16B,
                    note='направляющая толкателей кулачков на подшипнике цикла (ред. 0.16b)')
    if both == {'cam rod guide cap', 'cam rod guide'}:
        return dict(type='rigid', fastener='screw M2', status='described', doc=R16B,
                    note='крышка паза направляющей на винтах М2 (ред. 0.16b)')
    if both == {'pm-u bracket', 'frame back'}:
        return dict(type='rigid', fastener='screw M5 + T-nut', status='described', doc=R16B,
                    note='кронштейн рычажка ±u на заднем профиле рамы (ред. 0.16b)')
    if both == {'pm-u detent', 'pm-u bracket'}:
        return dict(type='rigid', fastener='screw M2', status='described', doc=R16B,
                    note='гребёнка рычажка ±u на кронштейне (ред. 0.16b)')
    if both == {'lift output guide', 'U-frame base'}:
        return dict(type='rigid', fastener='screw M3', status='described', doc=R16B,
                    note='направляющая выходного ползуна на плите рамы U (ред. 0.16b)')
    if both == {'lift bellcrank axle', 'lift bellcrank bracket'}:
        return dict(type='rigid', fastener='press', status='described', doc=R16B,
                    note='ось угловой качалки подъёма в кронштейне с натягом (ред. 0.16b)')
    if both == {'tape slider MGN7C', 'tape clamp'}:
        return dict(type='rigid', fastener='screw M2', status='described', doc='main.tex §«Крепёж» (ред. 0.16d)',
                    note='плита на каретке ленты: два винта М2 с потайной головкой в резьбовые отверстия каретки (ред. 0.16d)')
    if 'rotate tape tensioner' in both and both & {'tape slider MGN7C', 'tape clamp'}:
        return dict(type='contact_only', fastener='', status='described', doc='main.tex §«Крепёж» (ред. 0.16d)',
                    note='натяжитель — наконечник обратной ветви на пружине к плите каретки (ред. 0.16d)')
    if both == {'selector comb keeper l2', 'selector comb'}:
        return dict(type='rigid', fastener='seat', status='described', doc='main.tex §«Крепёж» (ред. 0.16d)',
                    note='замок l2 охватывает передний край гребёнки (лапка снизу, губа сверху), вперёд его держит балка (ред. 0.16d)')
    if both == {'selector comb keeper l2', 'beam -20'}:
        return dict(type='contact_only', fastener='', status='described', doc='main.tex §«Крепёж» (ред. 0.16d)',
                    note='балка в 0,1 мм перед замком l2: упор, если стержень давит язычок вперёд (ред. 0.16d)')
    if both == {'cycle trip lever', 'cycle trip link'}:
        return dict(type='rigid', fastener='hook', status='described', doc='main.tex §«Крепёж» (ред. 0.16d)',
                    note='конец тяги спуска загнут вниз в гнездо блока рычага, рычаг шире (ред. 0.16d; был винт М2 без места)')
    if any(n.startswith('selector comb keeper') for n in both) and 'selector comb' in both:
        return dict(type='rigid', fastener='screw M2', status='described', doc=R16B,
                    note='замок отверстия гребёнки тяг выбора: лапка под гребёнкой, винт М2 снизу (ред. 0.16b)')
    if both in ({'memory sleeve B', 'memory sector B'}, {'memory sleeve R', 'memory trip hub R'}):
        return dict(type='rigid', fastener='key', status='described', doc=R16B,
                    note='ступица на торце трубки: шпонка в пазу торца, вдоль оси держат соседняя ступица и накладка на щёке (ред. 0.16b)')
    if both in ({'lift fork', 'lift push rod pin'}, {'lift push rod', 'lift push rod cross pin'}, {'lift fork arm -1', 'lift fork arm pin -1'}, {'lift fork arm +1', 'lift fork arm pin +1'},
                {'line space rack', 'line space rack pin'}):
        return dict(type='rigid', fastener='press', status='described', doc=R16B,
                    note='штифт с натягом, ставится после того, как деталь на месте (ред. 0.16b)')
    # --- rev. 0.21: the lift collar's halves, the bush of the balance spring
    if both == {'lift collar half -1', 'lift collar half +1'}:
        return dict(type='contact_only', fastener=None, status='described', doc='main.tex §«Коромысла» (ред. 0.21)',
                    note='половины муфты сходятся на валу: с боков их держат плечи вилки, сверху диск челнока, снизу лапки держателя')
    if both == {'lift fork pin', 'lift balance bush'} or both == {'lift fork bracket', 'lift balance bush'}:
        return dict(type='rigid', fastener='seat', status='described', doc='main.tex §«Вес челнока» (ред. 0.21)',
                    note='втулка надета на ось вилки между кронштейном и стопорным кольцом')
    # --- rev. 0.17: the keyboard deck (one print with the fascia) on its rests on the comb bridge
    R17 = 'main.tex §«Корпус», «Дека клавиатуры» (ред. 0.17)'
    if any(n.startswith('case deck rest') and n.endswith(' pin') for n in both):
        return dict(type='rigid', fastener='press', status='described', doc=R17,
                    note='штифт 3×8 в натяг в опору деки и в отверстие Ø3 в верху бруса гребёнки (ред. 0.17)')
    if any(n.startswith('case deck rest') for n in both) and 'comb bridge' in both:
        return dict(type='rigid', fastener='pin', status='described', doc=R17,
                    note='опора деки охватывает брус щёками спереди и сзади, вдоль бруса её держит штифт (ред. 0.17)')
    if any(n.startswith('case deck rest') for n in both) and \
            any(n.startswith(('case keyboard deck', 'case keyboard strip')) for n in both):
        return dict(type='contact_only', fastener=None, status='described', doc=R17,
                    note='передняя кромка деки и задняя кромка полосы лежат на опоре (ред. 0.17)')
    if any(n.startswith('case keyboard deck') for n in both) and \
            any(n.startswith(('case keyboard strip', 'case tower front')) for n in both):
        return dict(type='contact_only', fastener=None, status='described', doc=R17,
                    note='дека встык с полосой и фасадом башни; держится на лице — уголками к верхнему поясу (ред. 0.17)')
    if any(n.startswith('winding ratchet pin') for n in both) and both & {'winding ratchet', 'winding gear'}:
        return dict(type='rigid', fastener='press', status='described', doc=R17,
                    note='штифт 2×6 в натяг: в храповик завода и в колесо завода (ред. 0.17)')
    if both == {'winding gear', 'winding ratchet'}:
        return dict(type='rigid', fastener='pin', status='described', doc=R17,
                    note='храповик завода на двух штифтах в колесе завода (ред. 0.17)')
    if both == {'winding click pin', 'rear cheek right'}:
        return dict(type='rigid', fastener='press', status='described', doc=R17,
                    note='ось собачки завода в натяг в правую щёку заднего барабана (ред. 0.17, 0.19)')
    # --- rev. 0.17: the escapement's switches, the W latch, the right margin's lock, the bell (main.tex, «Включатели спуска»)
    R17S = 'main.tex §«Спуск», «Включатели спуска» (ред. 0.17)'
    if any(n.endswith((' wire end', ' wire anchor')) for n in both):
        return dict(type='contact_only', fastener=None, status='described', doc=R17S,
                    note='наконечник троса в гнезде или под ушком детали: прижат натяжением троса (ред. 0.17)')
    if any(n.endswith('sheath stop') for n in both) and 'finger guard rod 1' not in both:
        return dict(type='rigid', fastener='press', status='described', doc=R17S,
                    note='втулка-упор оболочки запрессована в плиту или колодку (ред. 0.17)')
    AX17 = {'M coupling fork rod': 'escapement bracket', 'M coupling lever pin': 'memory lever M', 'back switch axle': 'rocker bracket',
            'finger guard rod 1': 'escapement bracket', 'finger guard rod 2': 'escapement bracket', 'esc follower axle': 'esc follower bracket',
            'W latch axle': 'W wire bracket', 'margin lock axle': 'escapement bracket', 'bell axle': 'bell bracket', 'bell stud': 'bell bracket'}
    for k_, v_ in AX17.items():
        if both == {k_, v_}:
            return dict(type='rigid', fastener='press', status='described', doc=R17S, note='ось / стержень запрессован в отверстие (ред. 0.17)')
    if both == {'M return cord', 'memory lever M'}:
        return dict(type='rigid', fastener='hook', status='described', doc=R17S,
                    note='шнур продет в отверстие на дне канавки ступицы M и завязан узлом (ред. 0.17)')
    if both == {'M sector stem', 'memory ratchet sector'}:
        return dict(type='rigid', fastener='press', status='described', doc=R17S, note='стержень запрессован в гнездо бобышки сектора (ред. 0.17)')
    if both in ({'memory ratchet sector', 'escapement bracket'}, {'M sector stem', 'escapement bracket'}):
        return dict(type='prismatic', fastener=None, status='described', doc=R17S,
                    note='квадратный стержень сектора скользит в окне верхней плиты, головка ложится на плиту (ред. 0.17)')
    # --- the case (rev. 0.12)
    if ga == 'case' and gb == 'case':
        if any(n.startswith('case standoff') for n in both):
            return dict(type='rigid', fastener='screw M3 + insert', status='described', doc=R14,
                        note='панель на упоре: винт М3 во вставку панели (ред. 0.14)')
        return dict(type='rigid', fastener='screw M3 + insert', status='described', doc='§«Корпус»: «швы скрепляются накладками на винтах (в модели их нет)»',
                    note='шов панелей: накладка на винтах М3 — не построена')
    if ga == 'case' or gb == 'case':
        o = pa if gb == 'case' else pb
        c = pb if gb == 'case' else pa
        if c['name'].startswith('case standoff') and o['group'] == 'frame':
            return dict(type='rigid', fastener='screw M5 + T-nut', status='described',
                        doc='§«Корпус»: «упоры, привёрнутые в пазы профиля (… винты М5 с Т-гайками — нет)»', note='винт М5 с Т-гайкой не построен')
        if 'pillar' in c['name'] and o['name'].startswith('carriage post'):
            return dict(type='planar_rest', fastener=None, status='described', doc='§«Корпус»: «пилястры … надеты на стойки»',
                        note='надета сверху; от подъёма держит только вес')
        return dict(type='contact_only', fastener=None, status='described', doc='§«Корпус»: «корпус не трогает механизма»',
                    note='касание корпуса с механизмом')
    # --- keys: cap on stem
    if {ga, gb} == {'keys'} and any(n.startswith('cap ') for n in both) and any(n.startswith('stem ') for n in both):
        return dict(type='rigid', fastener='press', status='described', doc=R14, note='колпачок на штоке: шток входит в гнездо колпачка на 4 мм (у колпачков на перемычке — на 3 мм), посадка с натягом, без клея (ред. 0.16b)')
    # --- shuttle: type blocks in sockets with an adjusting screw; comb pins pressed into the ring
    if 'shuttle' in both:
        o = pb if a == 'shuttle' else pa
        if o['name'].startswith('type block'):
            return dict(type='rigid', fastener='screw M3', status='described',
                        doc='§«Литерные блоки и челнок»: «в гнёзда с регулировочным винтом»', note='винт гнезда в модели не построен')
        if o['name'].startswith('comb pin'):
            return dict(type='rigid', fastener='press', status='described', doc='§«Литерные блоки и челнок»: «в кольце штифты сидят с натягом»',
                        note='в модели штифт касается отверстия без натяга')
        if o['name'].startswith('code comb'):
            return dict(type='rigid', fastener='via', status='described', doc=R16F,
                        note='гребёнка на двух штифтах с натягом, штифты запрессованы в пояс кольца (ред. 0.16b)')
    if any(n.startswith('code comb') for n in both) and any(n.startswith('comb pin') for n in both):
        return dict(type='rigid', fastener='press', status='described', doc=R16F,
                    note='гребёнка надета на свои два штифта с натягом: к поясу её прижимает посадка (ред. 0.16b; было «прижим к поясу — чем?»)')
    # --- rev. 0.14: the pinch rollers' bail (shaft in slots of the end plates, pulled by two springs to the feed roller)
    if 'pinch roller shaft' in both and any(n.startswith('pinch roller ') and n != 'pinch roller shaft' for n in both):
        return dict(type='rigid', fastener='press', status='described', doc=R14, note='резиновый ролик надет на ось с натягом (ред. 0.14)')
    if 'pinch roller shaft' in both and any(n.startswith('carriage end plate') for n in both):
        return dict(type='contact_only', fastener=None, status='described', doc=R14,
                    note='конец оси в пазу торцевой стенки, к валику её тянет пружина (ред. 0.14)')
    if 'feed roller' in both and any(n.startswith('pinch roller') for n in both):
        return dict(type='contact_only', fastener=None, status='described', doc=R14,
                    note='прижимной ролик катится по валику через лист; прижим — пружины оси (ред. 0.14)')
    # --- carriage: plates, bushings, tube, roller -- carriage frame
    if ga == 'carriage' and gb == 'carriage':
        return dict(type='rigid', fastener='screw M3', status='described', doc=R14,
                    note='сборка каретки: торцевые стенки на винтах М3 к трубе, валику и рейке, LM8UU в запрессовку, щёчки и кронштейны на М3 (ред. 0.14)')
    # --- U-frame: everything on the base plate
    if (a == 'U-frame base' or b == 'U-frame base'):
        o = pb if a == 'U-frame base' else pa
        if _bom(o).startswith('MGN12H'):
            return dict(type='rigid', fastener='screw M3', status='described', doc='§«U-образная рама и ползун»: «плита Д16Т на MGN12»',
                        note='каретки MGN12H на винтах М3 (по 4) — в модели нет')
        return dict(type='rigid', fastener='screw M3', status='described', doc=R14,
                    note='деталь на плите узла: винты М3 в резьбу плиты Д16Т (ред. 0.14)')
    # --- rev. 0.15: the eyelet of the N wire on the N lever's top bar
    if both == {'N wire eyelet', 'stop selector lever'}:
        return dict(type='rigid', fastener='screw M2', status='described', doc=R15, note='ушко троса N на верхней планке рычага N, винт М2 (ред. 0.15)')
    # --- rev. 0.14 (edge audit): parts that met by one edge now lie on a face and are screwed
    if 'paper deflector' in both and any(n.startswith('carriage end plate') for n in both):
        return dict(type='rigid', fastener='seat', status='described', doc='main.tex §«Крепёж» (ред. 0.16d)',
                    note='концы отклонителя бумаги в пазах щёчек стенок каретки: его держат стенки (ред. 0.16d)')
    if both == {'W latch rack', 'escapement rod Y'}:
        return dict(type='rigid', fastener='screw M2', status='described', doc=R14,
                    note='храповая планка лежит на площадке тяги Y, ушко на винте М2 (ред. 0.14)')
    # --- the frame and its posts, brackets, cheeks: 2020 profiles
    fixed = pa['mov'] == 'fixed' and pb['mov'] == 'fixed'
    if fixed:
        prof = {n for n in both if (n.startswith('frame ') or n.startswith('beam ') and not n.startswith('beam post'))}
        if prof:
            return dict(type='rigid', fastener='screw M5 + T-nut', status='described', doc=FRAME_NOTE,
                        note='деталь на профиле 2020: винт М5 с Т-гайкой не построен')
        return dict(type='rigid', fastener='screw M3', status='described', doc=FRAME_NOTE,
                    note='стык неподвижных деталей: вид крепежа не назван')
    # --- moving assemblies whose parts do not move against each other
    if pa['mov'] == pb['mov']:
        if any(n.startswith('selector bar') for n in both) and any(n.startswith('selector rod') for n in both):
            return dict(type='rigid', fastener='press', status='described', doc=R14, note='гнутый стержень выбора запрессован в отверстие планки (ред. 0.14)')
        if any(n.startswith('bail ') and ' guides ' in n for n in both) and any(n.startswith('tier carriage') for n in both):
            return dict(type='rigid', fastener='press', status='described', doc=R14,
                        note='пруток направляющей запрессован в кронштейн яруса (ред. 0.14)')
        return dict(type='rigid', fastener=None, status='missing', doc='—', note=f'детали одного движения ({pa["mov"]}) касаются; чем скреплены — нет')
    return None
