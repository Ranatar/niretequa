"""rev. 0.16b: the sound of the machine on the model page, from the model and the physics checks.
Usage: python3 -I tools/web/sound.py gen/web/sound.json

Nothing here is recorded. A blow is synthesised (tools/web/viewer.js, the sound section) as the response of the parts
that meet, each a set of its own modes (damped sines), to a force pulse of the contact's length, then of the machine's
body (base plate, frame, case) to that:
* modes of a part -- from its mass and inertia (gen/physics/mass.json) an equivalent box a >= b >= c, its material
  (E, density, loss factor); a slender part (a >= 3 b) rings as a free-free beam in both planes, a flat one as a plate
  (simply supported, m, n = 1..4), a chunky one as a block; the thickness of a flat part is its volume over a b (shells
  and ribbed parts are thinner than their box). Decay 1 / (pi f eta). These are estimates: the real parts are
  clamped, ribbed, screwed;
* the pulse -- a half sine as long as the contact: from the physics where it is computed (hammer 0.32 ms, carriage on
  U's finger 1.3 ms, stops 1 ms), otherwise from the contact's stiffness (Hertz between the materials);
* the strength -- the energy of the blow (J), from the physics: hammer, latch of the cycle, carriage on the finger,
  margin stop, feelers, key and frames on their stops; loudness as its square root;
* the moments -- for every sign and three winds (end of wind, middle, full) from stage 2b (gen/physics/stage2b.json):
  the shaft's angle against time, the blow, the feelers' arrival and bounce, the feed, the dog, the latch. The page
  turns the cycle by the same table, so what is seen and what is heard keep together;
* the governor's whirr and the gears' mesh follow the shaft's speed from that table.
Not modelled: the winding ratchet's teeth (12 to a turn of the arbor assumed), the rubber of the roller and of the
hammer's face beyond the contact's length, air in the case."""
import sys, os, json, math
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
from tpm_progress import Console

progress = Console("веб / звук")
import params as P  # noqa: E402

GEN = os.path.dirname(paths.MODEL)
PHY = os.path.join(GEN, 'physics')
J = lambda *p: json.load(open(os.path.join(*p), encoding='utf-8'))

# material: E (Pa), density (kg/m3), loss factor (with the joints of a machine, not the bare material)
MAT = {'PETG': (2.1e9, 1270, 0.035), 'сталь': (210e9, 7850, 0.01), 'алюминий': (70e9, 2700, 0.01), 'Д16Т': (72e9, 2780, 0.01),
       'латунь': (100e9, 8500, 0.01), 'фанера': (7e9, 600, 0.025), 'сталь+резина': (210e9, 7850, 0.03)}
NU = 0.3
F_LO, F_HI = 40.0, 12000.0
BETA = [4.730, 7.853, 10.996, 14.137, 17.279]


def mat_of(p):
    m = p['mat']
    for k in MAT:
        if m.startswith(k):
            return MAT[k]
    return MAT['PETG']


def box_of(mp):
    """equivalent box a >= b >= c (m) from mass and inertia; c from the volume where the part is a shell"""
    m = mp['m']
    I = np.linalg.eigvalsh(np.array(mp['I']))
    I1, I2, I3 = sorted(I)
    sq = lambda v: math.sqrt(max(v, 1e-12))
    a = sq(6 * (I2 + I3 - I1) / m); b = sq(6 * (I1 + I3 - I2) / m); c = sq(6 * (I1 + I2 - I3) / m)
    a, b, c = sorted((a, b, c), reverse=True)
    vol = mp.get('vol_cm3', 0) * 1e-6
    if vol > 0 and a * b > 0:
        c = max(3e-4, min(c, vol / (a * b)))
    return a, b, c


def modes(mp, p, n_max=14):
    E, rho, eta = mat_of(p)
    a, b, c = box_of(mp)
    cl = math.sqrt(E / rho)
    fs = []
    if a >= 3 * b:                                            # beam, both planes
        for h in (c, b):
            for i, bl in enumerate(BETA):
                fs.append((bl ** 2 / (2 * math.pi * a ** 2) * cl * h / math.sqrt(12), 1.0 / math.sqrt(i + 1) * (1.0 if h == c else 0.6)))
        fs.append((cl / (2 * a), 0.15))                       # the long axis
    elif b >= 3 * c:                                          # plate
        k = math.pi / 2 * cl * c / math.sqrt(12 * (1 - NU ** 2))
        for i in range(1, 5):
            for j in range(1, 5):
                fs.append((k * ((i / a) ** 2 + (j / b) ** 2), 1.0 / math.sqrt(i * j)))
    else:                                                     # block
        for i in range(1, 4):
            fs += [(i * cl / (2 * a), 0.5 / i), (i * cl / (2 * b), 0.4 / i), (i * cl / (2 * c), 0.3 / i)]
    fs = sorted([(f, g) for f, g in fs if F_LO <= f <= F_HI])[:n_max]
    out = []
    for f, g in fs:
        d = min(1.5, 1.0 / (math.pi * f * eta))
        out.append([round(f, 1), round(d, 4), round(g * radiation(f, math.sqrt(a * b)), 4)])
    return out


def radiation(f, size):
    """how well a part of this size gives its vibration to the air: a small source radiates as (k a)^2 below
    k a ~ 1 (k = 2 pi f / c of air), fully above"""
    ka = 2 * math.pi * f * size / 2 / 343.0
    return ka * ka / (1 + ka * ka)


def hertz_tau(m, v, R, ma, mb):
    """contact time of a sphere R (m) of effective mass m on a flat at v (m/s), materials ma, mb"""
    Es = 1.0 / ((1 - NU ** 2) / ma[0] + (1 - NU ** 2) / mb[0])
    return 2.87 * (m ** 2 / (R * Es ** 2 * max(v, 0.05))) ** 0.2


def main(out):
    progress.note(f"Звук машинки · чтение модели и результатов физики · {out}")
    parts = {p['name']: p for p in J(PHY, 'parts.json')}
    mass = {p['name']: p for p in J(PHY, 'mass.json')['parts']}
    B = J(PHY, 'stage2b.json')
    NC = J(PHY, 'node_c.json'); ND = J(PHY, 'node_d.json'); NF = J(PHY, 'node_f.json'); NB = J(PHY, 'node_b.json')
    NA = J(PHY, 'node_a.json')
    LK = J(paths.MODEL, 'links.json')

    def part_modes(name):
        return modes(mass[name], parts[name]) if name in mass and name in parts else []

    # ---- sources: the parts that meet in each kind of blow (their own modes; the body is added to all)
    SRC = {
        'blow': ['hammer', 'type block 0', 'shuttle', 'feed roller'],
        'blow2': ['hammer', 'type block 0'],
        'stop': ['cycle stop latch', 'cycle stop arm', 'cycle shaft'],
        'trip': ['cycle stop latch', 'cycle stop latch post'],
        'feeler': ['feeler W', 'code comb 0'],
        'detent': ['row detent wedge', 'row detent roller', 'row detent post'],
        'land': ['shuttle', 'pulley and detent wheel'],
        'sear': ['hammer sear', 'hammer collar'],
        'finger': ['escapement stop finger', 'escapement wheel and pinion', 'escapement bracket', 'carriage rack'],
        'dog': ['escapement dog', 'escapement wheel and pinion'],
        'wlatch': ['W latch pawl', 'W latch rack'],
        'key_bottom': ['lever k10', 'cap k10', 'key comb'],
        'key_top': ['stem k10', 'key comb', 'cap k10'],
        'frame': ['bail R bar A', 'bail R plate -1', 'bail R guides -1'],
        'margin': ['margin abutment', 'margin stop R', 'carriage end plate +1', 'escapement bracket'],
        'ratchet_ls': ['line space ratchet', 'line space pawl', 'feed roller'],
        'esc_click': ['escapement dog', 'escapement wheel and pinion'],
        'wind_click': ['winding crank', 'winding gear'],
        'lever_stop': ['return lever', 'line space guide'],
        'shift': ['tier carriage -1', 'shuttle'],
        'bell': ['bell cup', 'bell hammer'],                       # rev. 0.17
    }
    progress.note("Расчёт колебаний деталей и корпуса")
    pm = {}
    for k, names in SRC.items():
        for n in names:
            if n not in pm:
                pm[n] = part_modes(n)
    SRC = {k: [n for n in v if pm.get(n)] for k, v in SRC.items()}

    # ---- the body: base plate, frame profiles, the case's panels (gain by area: a larger panel radiates more)
    body = []
    for n, mp in mass.items():
        p = parts.get(n)
        if not p:
            continue
        if n == 'base plate' or n.startswith(('base plate ', 'frame ')) or (p['group'] == 'case' and p['kind'] == 'print' and mp['m'] > 0.01):
            a, b, c = box_of(mp)
            w = math.sqrt(a * b) / (1.0 if n.startswith('frame') else 0.6)
            for f, d, g in modes(mp, p, n_max=16):
                body.append([f, d, round(g * w, 4)])
    body = sorted(sorted(body, key=lambda m: -m[2])[:240])        # the strongest radiators

    # ---- energies and contact times
    st = mat_of(parts['hammer']); pe = MAT['PETG']; sl = MAT['сталь']
    c0 = NC['nominal_avg']['contacts']
    blow_dt = (c0[1]['t_ms'] - c0[0]['t_ms']) if len(c0) > 1 else 12.0
    blow_r = (c0[1]['v_in'] / c0[0]['v_in']) if len(c0) > 1 else 0.35
    dr = ND['options']['design']['rows'][0]
    fr_rows = NF['rows']
    fv = np.polyfit([r['v'] for r in fr_rows], [r['v_hit'] for r in fr_rows], 1) if len(fr_rows) > 1 else [0, 1.0]
    m_feeler = mass['feeler W']['m'] + 0.5e-3
    land_v = abs(NB['cases'][0]['flights'][0]['v_land'])
    m_lift = J(paths.MODEL, 'motor.json')['m_lift'] * 1e-3
    kA = NA['буква k10']
    m_key = kA['m_eff_g'] * 1e-3
    v_top = abs(kA['return_nominal']['v_top'])
    v_bot = 2 * P.KEY_TRAVEL * 1e-3 / (kA['press'][1]['t_full_ms'] * 1e-3)        # the finger's stroke, ends fastest
    fr_R = LK['frames']['R']
    J0 = B['J0'] if isinstance(B.get('J0'), (int, float)) else 5.66e-5
    m_stop = J0 / 0.015 ** 2                                                     # the shaft's inertia at the latch's arm
    E_margin = B['margin_stop']['rows'][0]['E_mJ'] * 1e-3
    v_margin = B['margin_stop']['rows'][0]['v_hit']
    k_pad = B['margin_stop']['rows'][0]['k']
    m_car = 2 * E_margin / v_margin ** 2
    K = dict(
        blow=dict(E=NC['nominal_avg']['E_impact_mJ'] * 1e-3, tau=c0[0]['dur_ms'] * 1e-3, dt2=blow_dt * 1e-3, r2=blow_r),
        stop=dict(E=None, tau=math.pi * math.sqrt(m_stop / 3.0e5)),
        trip=dict(E=0.05e-3, tau=0.25e-3),
        feeler=dict(E=0.5 * m_feeler, a=float(fv[1]), b=float(fv[0]), tau=hertz_tau(m_feeler, 1.0, 1.0e-3, sl, pe)),   # E at 1 m/s; the event gives v
        detent=dict(E=0.15e-3, tau=hertz_tau(1.6e-3, 0.3, 2e-3, sl, sl)),
        land=dict(E=0.5 * m_lift * land_v ** 2, tau=1.0e-3),
        sear=dict(E=0.08e-3, tau=0.3e-3),
        finger=dict(E=dr['E_hit_mJ'] * 1e-3, tau=dr['contact_ms'] * 1e-3),
        dog=dict(E=0.15e-3, tau=0.3e-3),
        wlatch=dict(E=0.05e-3, tau=0.25e-3),
        key_bottom=dict(E=0.5 * m_key * v_bot ** 2, tau=1.0e-3),
        key_top=dict(E=0.5 * m_key * v_top ** 2, tau=1.0e-3),
        frame=dict(E=0.5 * fr_R['mass_g'] * 1e-3 * v_top ** 2, tau=hertz_tau(fr_R['mass_g'] * 1e-3, v_top, 2.5e-3, sl, pe)),
        margin=dict(E=E_margin, tau=math.pi * math.sqrt(m_car / k_pad)),
        ratchet_ls=dict(E=0.03e-3, tau=0.2e-3),
        esc_click=dict(E=0.3e-3, tau=0.25e-3),
        wind_click=dict(E=0.06e-3, tau=0.25e-3),
        lever_stop=dict(E=1.0e-3, tau=0.8e-3),
        shift=dict(E=2.0e-3, tau=1.0e-3),
        bell=dict(E=0.4e-3, tau=0.08e-3),          # rev. 0.17: a steel ball on a brass cup (spring 0.3 N over 4.9 mm, about half kept)
    )

    # ---- the cycles: every sign at three winds
    winds = B['winds']
    WIND = ['M_need', 'mid', 'M_max']
    cyc = {}
    for e in progress.track("События звука по сетке циклов", B['grid'],
                            describe=lambda e: f"{e['key']} · {e['wind']}"):
        if e['wind'] not in WIND:
            continue
        bd = e['bands']
        pts = [(0.0, 0.0), (30.0, e['law']['segs'].get('0-30'))]
        pts += [(P.CYCLE['out'][1], bd.get('out_end')), (e['F'].get('arrive_max_deg'), bd.get('feelers')), (e['C'].get('impact_deg'), bd.get('blow')),
                (P.CYCLE['ribbon'][1], bd.get('ribbon_end')), (P.CYCLE['detent'][1], bd.get('detent_out')), (200.0, bd.get('off_200')),
                (e['D'].get('settle_deg'), bd.get('carriage_settled')), (P.CYCLE['dog'], bd.get('dog')), (P.CYCLE['wlatch'], bd.get('wlatch')),
                (P.CYCLE['u_in'][1], bd.get('u_out')), (360.0, bd.get('latch'))]
        pts = sorted([(a, t) for a, t in pts if a is not None and t is not None])
        tab = []
        for a, t in pts:
            if not tab or (a > tab[-1][0] and t > tab[-1][1]):
                tab.append((a, t))
        tA = lambda ang: float(np.interp(ang, [p[0] for p in tab], [p[1] for p in tab]))
        ev = []
        if e['C'].get('impact_deg') is not None:
            ev.append(['blow', round(bd['blow'], 2), round(e['C']['v'] / 5.0, 3)])
            if e['C'].get('n_contacts', 1) > 1:
                ev.append(['blow2', round(bd['blow'] + blow_dt, 2), round(blow_r * e['C']['v'] / 5.0, 3)])
            if e['C'].get('home_deg'):
                ev.append(['sear', round(tA(e['C']['home_deg']), 2), 1])
        for ch, f in (e['F'].get('ch') or {}).items():
            if f.get('arrive_deg') is None:
                continue
            vh = K['feeler']['a'] + K['feeler']['b'] * f['v']
            ev.append(['feeler', round(tA(f['arrive_deg']), 2), round(vh, 3)])
            if (f.get('bounce_mm') or 0) > 0.05:                      # down again after the bounce: t = 2 sqrt(2 h / a), a ~ v2 / 2s
                ev.append(['feeler', round(tA(f['arrive_deg']) + 2.0 * math.sqrt(2 * f['bounce_mm'] * 1e-3 / 400.0) * 1e3, 2),
                           round(vh * 0.3, 3)])
        ev.append(['land', round(bd['out_end'], 2), 1 if not e['idle'] else 0.5])
        ev.append(['detent', round(tA(P.CYCLE['detent'][0] + 35), 2), 1])
        ev.append(['land', round(tA(P.CYCLE['back'][1]), 2), 0.6])
        if e['D'].get('feed'):
            t0 = bd['feed_start']
            ev.append(['dog', round(t0, 2), 0.6])                            # dog D out: the carriage goes
            ev.append(['finger', round(t0 + e['D']['t_hit_ms'], 2), 1])
            if (e['D'].get('rebound_max_u') or 0) > 0.2:
                ev.append(['finger', round(t0 + e['D']['t_hit_ms'] + 6.0, 2), round(min(0.6, 0.4 * e['D']['rebound_max_u']), 3)])
            ev.append(['dog', round(bd['dog'], 2), 1])
            ev.append(['wlatch', round(bd['wlatch'], 2), 1])
            ev.append(['roll', round(t0, 2), round(e['D']['t_hit_ms'], 2)])     # the carriage runs on its rails
        ev.append(['trip', 0.0, 1])
        ev.append(['stop', round(bd['latch'], 2), round(math.sqrt(e['E']['E_stop_mJ'] / 18.4), 3)])
        ev.sort(key=lambda x: x[1])
        key = 'idle' if e['key'] == 'SP' else f"{e['pos']},{e['row']}"           # the page knows the cell, not the font's item
        cyc.setdefault(key, {})[e['wind']] = dict(T=round(bd['latch'], 2), tab=[[round(a, 2), round(t, 2)] for a, t in tab], ev=ev)
    K['stop']['E'] = 18.4e-3
    K['blow2'] = dict(K['blow'])


    res = dict(
        note='tools/web/sound.py: синтез по модели и расчётам ступени 2б; записей нет',
        modes={n: v for n, v in pm.items() if v}, src=SRC, K=K, body=body,
        winds=[winds[w] for w in WIND], wind_names=WIND, cyc=cyc,
        gov=dict(ratio=P.CYCLE and (32 / 8), blades=4, mesh=[[32, 1.0], [8, 4.0]]),
        ls_teeth=39, esc_u=1, wind_teeth=12,
    )
    json.dump(res, open(out, 'w', encoding='utf-8'), ensure_ascii=False, separators=(',', ':'))
    print(f'sound: {len(res["modes"])} parts with modes, body {len(res["body"])} modes, {len(cyc)} signs x {len(WIND)} winds, '
          f'{os.path.getsize(out) / 1e3:.0f} kB')
    for k in ('blow', 'stop', 'finger', 'margin', 'key_bottom', 'key_top', 'frame', 'land'):
        print(f'  {k}: E {K[k]["E"] * 1e3:.2f} mJ, contact {K[k]["tau"] * 1e3:.2f} ms')
    for n in ('hammer', 'cycle shaft', 'bail R bar A', 'key comb', 'feeler W'):
        print('  ', n, box_of(mass[n]), pm.get(n, [])[:4])


if __name__ == '__main__':
    main(sys.argv[1])
