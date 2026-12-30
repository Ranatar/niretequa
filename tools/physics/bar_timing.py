"""rev. 0.16: does the sheet go down in time for a nasal bar, now that k_bar is read in the bar's own cycle?

Until 0.16 the bar key put k_bar into sector H when it was pressed (slide T on its screw), before the cycle began. Now
feeler H reads k_bar from the bar's cell between 118 and 140 deg, and the sheet must be down by k_bar steps before the
blow (158 deg). The O wire pulls the shift carrier through its drive spring from the moment the key is down, so the
finger already leans on step h (worst: 0); as the feeler draws slide H the sector turns and the finger follows it,
step by step, to k_bar. The carrier drives the shift wire, the rocker and the roller with the sheet.

The model: one mass on the wire (carrier, finger, wire, the roller's group reduced to the wire through the rocker's
arm L_ROCK, the sheet), the drive spring (preload F0 + rate k on its squeeze, the pull of the O wire minus the
carrier's travel) against the carrier's return spring, the rocker's spring over the shift wire's efficiency and the
carrier's friction. rev. 0.24a: the return springs with their rates, which were left out (0.8 N at every step): as they
were then drawn they came to 3.6 N at the last step, and the sheet would have stopped half way; the drive spring stands
on the carrier, so the O wire's friction is the finger's load, not the drive's loss. The
sector's step is a stop that moves with slide H (whole steps); on it the carrier rebounds with e = 0.3. The cycle
turns at a constant speed: the governor's free speed (0.25 s a turn), the fastest node H allows (0.18 s) and an
average (0.30 s). Settled: within 0.2 mm of wire (0.05 mm of sheet) from then on.
Writes gen/physics/bar_timing.json and docs/src/gen/bar_timing.tex.
Usage: python3 -I tools/physics/bar_timing.py"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402 rev. 0.16b: all tools/ folders
sys.path.insert(0, os.path.join(HERE, '..', 'model'))
import units as U
import params as P
import parts as PT
import heightblock as HB

F0, K_SPR = HB.DRV['F0'], HB.drive_rate()     # the drive spring in the carrier: preload (N) and rate (N/mm)
ETA = 0.8                        # Bowden wire, curved
MU = 0.15                        # N, the carrier on its rod
E_STOP = 0.3
STRIKE = P.CYCLE['strike']
TOL = 0.2                        # mm of wire
WIRE_G = 0.9                     # inner wire 0.5 mm, 0.6 m


def f_ret(x):
    """what pulls the carrier back at travel x (mm): its spring, and the rocker's through the shift wire (after the free S0)"""
    return HB.HCS['F0'] + HB.hcs_rate() * x + (HB.RCK_S['F0'] + HB.rocker_rate() * max(0.0, x - HB.S0)) / ETA


def left(k, q=1.0):
    """what is left of the drive on step k with a spring q times as strong, N"""
    x = HB.S0 + HB.DS * k
    return q * (F0 + K_SPR * (HB.o_pull(16.0) - x)) - f_ret(x) - MU


def eff_mass():
    M = {x['name']: x for x in json.load(open(os.path.join(U.GEN, 'mass.json')))['parts']}
    L = HB.L_ROCK * 1e-3
    roll = ('feed roller', 'feed roller shaft end', 'feed roller shaft right', 'roller knob -1', 'roller knob +1', 'shift detent wheel', 'line space ratchet')
    I = sum(M[n]['I'][0][0] for n in roll if n in M)
    r = P.ROLLER[2] * 1e-3
    I += M['paper']['m'] * r * r                                   # the sheet moves with the roller's surface
    rock = M['shift rocker']; I += rock['I'][0][0] + rock['m'] * (0.012 ** 2)   # the rocker about the shaft (centroid ~12 mm down)
    m = M['H carrier']['m'] + M['H finger']['m'] + M['H drive clip']['m'] + M['H wire ferrule S']['m'] + WIRE_G * 1e-3 + I / (L * L)
    return m, dict(I_roller_group=I, m_wire_eq=m)


def run_one(kbar, T, m):
    pull = HB.o_pull(16.0)
    x = HB.S0                                                       # the finger on step 0
    v = 0.0
    dt = 2e-5
    t = 0.0
    a0 = 100.0
    settled_at = None
    final = HB.S0 + HB.DS * kbar
    hist = []
    held = 0.0
    while True:
        a = a0 + 360.0 * t / T
        f_free = 1.0 - PT.cam_lift('read', a)
        tH = min(f_free * P.READ_TRAVEL, P.READ_C0 + P.READ_K * kbar)
        held = max(held, max(0.0, tH - P.READ_C0))                  # the pawl keeps what the feeler gave
        slide = held
        stop = HB.S0 + HB.DS * math.floor(slide / HB.DS + 1e-9)
        e = max(0.0, pull - x)
        F = F0 + K_SPR * e - f_ret(x) - (MU if v >= 0 else -MU)
        acc = F / m * 1e3                                           # mm/s^2
        v += acc * dt
        x += v * dt
        if x >= stop:
            x = stop
            if v > 0:
                v = -E_STOP * v
        t += dt
        hist.append((a, x))
        if abs(x - final) < TOL:
            if settled_at is None:
                settled_at = a
        else:
            settled_at = None
        if a > STRIKE + 40:
            break
    return dict(kbar=kbar, T=T, settled_deg=round(settled_at, 1) if settled_at else None,
                margin_deg=round(STRIKE - settled_at, 1) if settled_at else None,
                margin_ms=round((STRIKE - settled_at) / 360.0 * T * 1e3, 1) if settled_at else None,
                F_drive_end=round(left(kbar), 3))


def main():
    m, info = eff_mass()
    import data as D, typeblocks as TB
    TB.heights()
    out = dict(model=dict(F0=F0, k=K_SPR, eta=ETA, F_ret=[round(f_ret(HB.S0), 3), round(f_ret(HB.S0 + 10.0), 3)], left_10=round(left(10), 3), left_10_weak=round(left(10, 0.9), 3), e=E_STOP, m_eff_g=round(m * 1e3, 2), strike_deg=STRIKE,
                          read_deg=[P.CYCLE['read'][0] - P.READ_RAMP[0], P.CYCLE['read'][0]], **{k: v for k, v in info.items() if k != 'm_wire_eq'}),
               runs=[])
    for kbar in (D.K_BAR, 7):
        for T in (0.18, 0.25, 0.30):
            out['runs'].append(run_one(kbar, T, m))
    worst = min(r['margin_deg'] for r in out['runs'] if r['margin_deg'] is not None)
    out['ok'] = all(r['margin_deg'] is not None and r['margin_deg'] > 0 for r in out['runs'])
    out['worst_margin_deg'] = worst
    json.dump(out, open(os.path.join(U.GEN, 'bar_timing.json'), 'w'), ensure_ascii=False, indent=1)
    f = lambda x, n=1: f"{x:.{n}f}".replace('.', '{,}')
    w = min(out['runs'], key=lambda r: r['margin_deg'] if r['margin_deg'] is not None else -1e9)
    tex = [f"\\newcommand\\btmeff{{{f(m * 1e3, 1)}}}", f"\\newcommand\\btFzero{{{f(F0, 1)}}}", f"\\newcommand\\btk{{{f(K_SPR, 2)}}}",
           f"\\newcommand\\btworstdeg{{{f(w['margin_deg'], 0)}}}", f"\\newcommand\\btworstms{{{f(w['margin_ms'], 1)}}}",
           f"\\newcommand\\btworstset{{{f(w['settled_deg'], 0)}}}", f"\\newcommand\\btworstk{{{w['kbar']}}}", f"\\newcommand\\btworstT{{{f(w['T'], 2)}}}",
           f"\\newcommand\\btkbar{{{D.K_BAR}}}"]
    pull = HB.o_pull(16.0); work = (F0 * pull + K_SPR * pull ** 2 / 2) / ETA                    # on step 0, all of the wire's way into the spring
    tex += [f"\\newcommand\\btretA{{{f(f_ret(HB.S0), 1)}}}", f"\\newcommand\\btretB{{{f(f_ret(HB.S0 + 10.0), 1)}}}",
            f"\\newcommand\\btleft{{{f(left(10), 1)}}}", f"\\newcommand\\btweak{{{f(left(10, 0.9), 1)}}}",
            f"\\newcommand\\btFmax{{{f(F0 + K_SPR * pull, 1)}}}", f"\\newcommand\\btwork{{{f(work, 0)}}}"]
    assert left(10, 0.9) > 0.15, left(10, 0.9)
    for r in out['runs']:
        if r['kbar'] == D.K_BAR and r['T'] == 0.25:
            tex.append(f"\\newcommand\\btalcset{{{f(r['settled_deg'], 0)}}}")
    open(paths.tex('bar_timing.tex'), 'w').write('\n'.join(tex) + '\n')
    print(json.dumps(out, ensure_ascii=False)[:1500])


if __name__ == '__main__':
    main()
