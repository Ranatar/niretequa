"""Masses, centres of mass and inertia of the parts (spec §3.3), SI. Fill fraction f of printed parts: 1 for small or
thin-walled parts, FILL_BIG for large ones (as motor.py); the 2020 profiles by their linear mass, not their solid mesh.
Writes gen/physics/mass.json. Usage: python3 -I tools/physics/mass.py"""
import sys, os, json, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402 rev. 0.16b: all tools/ folders
import units as U
import numpy as np
import trimesh
import meshes as MS

FILL_BIG = 0.5
CATALOG_KG = {'MGN12H': 0.054, 'MGN7C': 0.010}     # rev. 0.16d: HIWIN MG series catalogue (blocks with end caps and balls)
BIG_CM3 = 20.0                 # printed parts above 20 cm3 of solid volume count as large (walls are a small share)


def is_profile(p):
    return (p['bom'] or '').startswith('2020x')


def props(S, f_big=FILL_BIG, f_small=1.0):
    out = []
    for i, p in enumerate(S.parts):
        tm = trimesh.Trimesh(S.V[i] * U.MM, S.F[i], process=False)
        vol = abs(float(tm.volume))
        mat = p['mat'] or ''
        if p['kind'] == 'inlay' or mat == '':
            mat = 'PETG'
        rho = U.RHO.get(mat, 1.27) * 1000.0
        f = 1.0
        if mat.startswith('PETG') or mat == 'пластик':
            f = f_big if vol * 1e6 > BIG_CM3 else f_small
        if p['kind'] == 'ref':
            if p['name'] == 'paper':
                ext = S.hi[i] - S.lo[i]
                m = U.PAPER_KG_M2 * float(ext[0] * U.MM) * float(max(ext[1], ext[2]) * U.MM)
            else:
                m = 0.006                     # ribbon in the vibrator (links.json ribbon.mass_g)
            c = (S.V[i].mean(0) * U.MM)
            out.append(dict(m=m, c=c.tolist(), I=np.zeros((3, 3)).tolist(), vol_cm3=vol * 1e6, rho=0, f=0, how='ref'))
            continue
        if mat == 'сталь+резина':           # «вал 6 мм с резиновой трубкой 14 мм» (feed roller): steel core + rubber skin
            L = float((S.hi[i] - S.lo[i]).max() * U.MM)
            r_out = float(np.sort(S.hi[i] - S.lo[i])[0] * U.MM / 2)
            m = 7850 * math.pi * 0.003 ** 2 * L + 1200 * math.pi * (r_out ** 2 - 0.003 ** 2) * L
            tm.density = m / max(vol, 1e-12); how = 'steel 6 mm + rubber'
            c = tm.center_mass; I = tm.moment_inertia
            out.append(dict(m=float(tm.mass), c=np.asarray(c).tolist(), I=np.asarray(I).tolist(), vol_cm3=vol * 1e6, rho=rho, f=1.0, how=how))
            continue
        if p['name'] == 'mainspring':          # the mesh is a solid annulus; the strip is 32 x 0.8 mm, L from motor.json
            mj = json.load(open(os.path.join(paths.MODEL, 'motor.json')))['spring']
            m = 7850.0 * mj['b'] * mj['t'] * mj['L'] * 1e-9
            tm.density = m / max(vol, 1e-12)
            how = 'strip 32x0.8, L motor.json'
        elif p['name'] == 'rear mainspring':     # rev. 0.19
            mj = json.load(open(os.path.join(paths.MODEL, 'motor.json')))['spring']
            m = 7850.0 * mj['b2'] * mj['t2'] * mj['L2'] * 1e-9
            tm.density = m / max(vol, 1e-12)
            how = 'strip, L motor.json'
        elif p['name'] == 'winding chain':       # rev. 0.19: 05B-1, catalogue
            m = 0.18 * 62 * 0.008
            tm.density = m / max(vol, 1e-12)
            how = 'chain 0.18 kg/m'
        elif (p['bom'] or '') in CATALOG_KG:   # rev. 0.16d: a carriage of a linear guide is not solid steel (catalogue mass)
            m = CATALOG_KG[p['bom']]
            tm.density = m / max(vol, 1e-12)
            how = f'catalogue {m * 1e3:.0f} g'
        elif is_profile(p):
            L = float((S.hi[i] - S.lo[i]).max() * U.MM)
            m = U.PROFILE_2020_KG_M * L
            tm.density = m / max(vol, 1e-12)
            how = 'profile 0.5 kg/m'
        else:
            tm.density = rho * f
            how = f'rho {rho:.0f} f {f}'
        try:
            c = tm.center_mass; I = tm.moment_inertia
        except Exception:
            c = S.V[i].mean(0) * U.MM; I = np.zeros((3, 3))
        out.append(dict(m=float(tm.mass), c=np.asarray(c).tolist(), I=np.asarray(I).tolist(), vol_cm3=vol * 1e6, rho=rho, f=f, how=how))
    return out


def main():
    S = MS.Snap()
    full = props(S, 1.0, 1.0)
    nom = props(S)
    pm = sum(full[i]['m'] for i, p in enumerate(S.parts) if p['kind'] in ('print', 'inlay') and (p['mat'] or 'PETG').startswith('PETG'))
    cm = sum(full[i]['m'] for i, p in enumerate(S.parts) if p['group'] == 'case')
    mj = json.load(open(os.path.join(paths.MODEL, 'model.json')))['numbers']
    tot = sum(x['m'] for x in nom)
    res = dict(print_mass_solid_g=pm * 1e3, model_print_mass_g=mj['print_mass_g'], case_mass_solid_g=cm * 1e3, model_case_mass_g=mj['case_mass_g'],
               total_nominal_kg=tot, parts=[dict(name=p['name'], **nom[i]) for i, p in enumerate(S.parts)],
               solid=[dict(name=p['name'], m=full[i]['m']) for i, p in enumerate(S.parts)])
    json.dump(res, open(os.path.join(U.GEN, 'mass.json'), 'w'), ensure_ascii=False, indent=0)
    print(f"print solid {pm*1e3:.0f} g (model {mj['print_mass_g']}), case solid {cm*1e3:.0f} g (model {mj['case_mass_g']}), total nominal {tot:.2f} kg")
    by = {}
    for i, p in enumerate(S.parts):
        by[p['group']] = by.get(p['group'], 0) + nom[i]['m']
    print({k: round(v * 1e3) for k, v in sorted(by.items(), key=lambda x: -x[1])})


if __name__ == '__main__':
    main()
