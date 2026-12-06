"""LaTeX tables from gen/fdm/fdmsim.json and gen/fdm/stamps/stamps.json (rev. 0.16b: the places are in tools/paths.py).
Usage: python3 -I tables_fdm.py GEN_DIR STAMPS_DIR"""
import sys, os, json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402 rev. 0.16b: all tools/ folders
gen, stl = sys.argv[1:3]
S = json.load(open(os.path.join(paths.FDM, 'fdmsim.json')))
rows = []
for r in S:
    rows.append(f"{r['nozzle'].replace('.', ',')} & {r['em']}'' & {r['em_mm']:.2f} & {100*r['loss_med']:.1f} & {r['n_loss5']} & "
                f"{100*r['fill_med']:.1f} & {r['n_fill5']}\\\\\n")
open(paths.tex('tab_fdmsim.tex'), 'w').write(''.join(rows))
T = json.load(open(os.path.join(paths.STAMPS, 'stamps.json')))
names = {'sample': 'строки на квенья и синдарине', 'control': 'контрольный текст', 'sheet': 'все 86 литер (8 рядов по 11)'}
rows = []
for t in T:
    kind = t['file'].rsplit('_', 1)[1].replace('.stl', '')
    rows.append(f"\\texttt{{{t['file'].replace('_', '\\_')}}} & {names[kind]} & {t['em_mm']:.2f} & {t['pmin']:.2f} & "
                f"{t['W']:.0f}$\\times${t['H']:.0f}\\\\\n")
open(paths.tex('tab_stamps.tex'), 'w').write(''.join(rows))
