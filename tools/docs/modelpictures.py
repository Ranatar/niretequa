"""rev. 0.18c: the model's pictures for the document (gen/model/renders/*.png), drawn apart from the model's build
(tools/model/build.py drew them until 0.18b): the parts at rest with the holes the view cuts (bores.py), and the states
each picture needs. The cables' housings (group 'sheath') are left out of every picture but iso_back (the document's
figure of the housings): they hide the mechanism and draw the eye.

Usage: python3 -I tools/docs/modelpictures.py gen/model"""
import os, sys, math, time, dataclasses
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
from tpm_progress import Console
import params as P  # noqa: E402
import parts as PT  # noqa: E402
import geo, render, bores  # noqa: E402

progress = Console('рисунки модели')


def view_parts():
    parts = PT.build(PT.State())
    cuts, _ = bores.plan(parts)
    view_m, _ = bores.apply(parts, cuts, 'view')
    return [dataclasses.replace(p, mesh=view_m[p.name]) if p.name in view_m else p for p in parts]


def run(parts, out):
    t0 = time.time()
    def objs(ps, clip=None, hide=(), case=False, sheaths=False):
        res = []
        if not sheaths:                                 # rev. 0.18c: the housings only where asked for
            ps = [p for p in ps if p.group != 'sheath']
        if case and any(p.name == 'case device relief' for p in ps):      # rev. 0.14: the relief, painted as the decal
            import case as CASE
            for k, (V, F, col) in enumerate(CASE.relief_painted()):
                res.append((V, F, col, 100000 + k))
            ps = [p for p in ps if p.name != 'case device relief']
        for i, p in enumerate(ps):
            if any(h == p.group or p.name.startswith(h) for h in hide):
                continue
            if p.group == 'case' and not case:          # rev. 0.12: the mechanism's pictures are drawn without the case
                continue
            m = p.mesh
            if clip is not None:
                m = m ^ clip
                if m.is_empty():
                    continue
            V, F = geo.to_arrays(m)
            res.append((V, F, p.color, i))
        return res


    def save(img, name, crop=False):
        if crop:                                   # trim the white margins around a detail view
            import PIL.ImageOps
            img = PIL.ImageOps.expand(img.crop(PIL.ImageOps.invert(img.convert('L')).getbbox()), 24, 'white')
        img.save(os.path.join(out, 'renders', name + '.png'))
        progress.note(f'Сохранён рендер {name}.png')


    progress.note("Рендеры модели, разрезов и узлов")
    views = {}
    img, _ = render.render(objs(parts), ((-560, -760, 640), (0, -140, 120)), W=2000, H=1500); save(img, 'iso_front')
    img, _ = render.render(objs(parts, sheaths=True), ((640, 680, 600), (0, -80, 130)), W=2000, H=1500); save(img, 'iso_back')
    half = geo.box(-14, 0, -500, 300, -10, 500)
    img, _ = render.render(objs(parts, clip=half), ((900, 0, 170), (0, -130, 170)), W=2200, H=1100, light=(0.6, -0.3, 0.8))
    save(img, 'section_x0')
    sel = PT.build(PT.State(pos=9.0, row=6.0, detent=1.0))
    HIDE_UNIT = ('carriage', 'paper', 'keys', 'plates', 'bails', 'sectors', 'ribbon', 'frame', 'esc', 'hammer', 'U-frame arm', 'MGN12H',
                 'levers', 'drive', 'select')
    img, _ = render.render(objs(sel, hide=HIDE_UNIT), ((380, 300, 420), (20, -50, 150)), W=1800, H=1400); save(img, 'print_unit')
    img, _ = render.render(objs(sel, hide=HIDE_UNIT + ('shuttle', 'type block', 'guide rod', 'shuttle bushing')),
                           ((250, 120, 300), (40, -40, 112)), W=1800, H=1200); save(img, 'unit_top')
    drv = [p for p in parts if p.group in ('drive', 'select', 'sectors') or p.name.startswith(('frame side +1', 'beam'))]
    img, _ = render.render(objs(drv), ((560, -520, 380), (150, -140, 40)), W=2000, H=1400); save(img, 'drive')
    img, _ = render.render(objs(parts, hide=('uframe', 'shuttle', 'hammer', 'carriage', 'paper', 'ribbon', 'esc', 'keys', 'frame', 'drive')),
                           ((-300, -560, -260), (0, -280, 40)), W=1800, H=1200, light=(0.3, -0.5, -0.8)); save(img, 'code_under')
    sh = [p for p in parts if p.group == 'shuttle' and ('type block' in p.name or p.name == 'shuttle')]
    img, _ = render.render(objs(sh), ((180, 260, 330), (0, -60, 225)), W=1600, H=1500); save(img, 'shuttle')
    # rev. 0.8: pictures of the links worked out
    mid = PT.State(pos=8.0, row=5.0, bits=('r8', 'l1', 'l4'), cycle=90.0, detent=0.0)
    HIDE_SEL = ('carriage', 'paper', 'keys', 'plates', 'bails', 'sectors', 'ribbon', 'frame', 'esc', 'hammer', 'levers', 'shuttle',
                'type block', 'shaft', 'guide rod', 'shuttle bushing', 'U-frame arm', 'select', 'drive')
    img, _ = render.render(objs(PT.build(mid), hide=HIDE_SEL), ((0, -150, 420), (0, -10, 110)), W=2200, H=1300, light=(0.2, -0.4, 0.9))
    save(img, 'select_unit')
    fr = PT.build(PT.State(frames={'R': 16.0, 'W': 6.0, 'B': 4.0, 'C': 2.0}))
    FR_KEEP = ('bails', 'sectors', 'levers')
    img, _ = render.render(objs([p for p in fr if p.group in ('bails', 'sectors')], clip=geo.box(60, 200, -420, -150, -20, 120)),
                           ((520, -700, 260), (140, -300, 40)), W=2000, H=1400); save(img, 'frames')
    rd = PT.build(PT.State(row=5.0, detent=1.0, bits=('l1', 'l4')))
    img, _ = render.render(objs([p for p in rd if p.name.startswith(('lift fork', 'lift balance', 'row detent', 'lift collar', 'lift push', 'lift bellcrank'))]),
                           ((-60, -330, 260), (-110, -70, 140)), W=1600, H=1200); save(img, 'row_detent')
    hm = PT.build(PT.State(cock=1.0))
    img, _ = render.render(objs([p for p in hm if p.name.startswith(('hammer', 'U-frame arm'))]),
                           ((180, 220, 300), (0, 60, 180)), W=1400, H=1300); save(img, 'hammer_cock')
    lk = PT.build(PT.State(lock=1.0, pressed={14: 1.0}))
    from PIL import Image
    lps = [p for p in lk if p.name.startswith(('lever ', 'lock', 'ball race'))]
    ims = []
    for x in (PT.lever_x(14), PT.lever_x(15)):   # section through the pressed lever and its neighbour
        im, _ = render.render(objs(lps, clip=geo.box(x - 1.6, x + 1.6, -235, -160, 20, 75)), ((x - 400, -197, 48), (x, -197, 48)),
                              W=900, H=700, scale=9)
        ims.append(im)
    img = Image.new('RGB', (1820, 700), 'white'); img.paste(ims[0], (0, 0)); img.paste(ims[1], (920, 0))
    import PIL.ImageOps
    img = img.crop(PIL.ImageOps.invert(img.convert('L')).getbbox()); img = PIL.ImageOps.expand(img, 20, 'white')
    save(img, 'lock')
    # rev. 0.8b: stops of the print unit (a mark below the line, memory c = 4) and the O link
    st_m = PT.State(slide_u=12.0, frames={'O': 16.0, 'N': 16.0}, mem={'C': 4.0, 'B': 6.0})
    pm = PT.build(st_m)
    keep = ('stop', 'memory sleeve', 'memory sector', 'memory trip hub', 'memory pawls', 'sector axis', 'sector bracket', 'bail N', 'bail C', 'bail B', 'zero stop', 'slide return', 'U-frame base')
    img, _ = render.render(objs([p for p in pm if p.name.startswith(keep)], clip=geo.box(125, 180, -345, -130, 30, 115)),
                           ((420, -560, 330), (150, -250, 75)), W=2000, H=1500)
    save(img, 'stops', crop=True)
    img, _ = render.render(objs([p for p in pm if p.name.startswith(('O ', 'W follower axis', 'bail O', 'lock bail guide -1', 'U-frame base'))],
                                clip=geo.box(-160, -100, -345, -150, 10, 112)), ((-560, -560, 300), (-125, -250, 60)), W=2000, H=1500)
    save(img, 'olink', crop=True)
    # rev. 0.15: the H block -- sector H by a letter of height 10 under a tehta (bracket hidden), and the shift rocker
    st_h = PT.State(slide_u=P.MARK_REF_U + 4, frames={'O': 16.0}, mem={'H': 10.0, 'B': 4.0})
    ph = PT.build(st_h)
    _loc = [p for p in ph if p.group == 'height' and p.name != 'H bracket' and p.mesh.bounding_box()[0] > -230 and p.mesh.bounding_box()[3] < -170]
    img, _ = render.render(objs(_loc), ((300, -100, 500), (-205, -300, 95)), W=2000, H=1600)
    save(img, 'hblock', crop=True)
    _rb = next(p for p in ph if p.name == 'shift rocker').mesh.bounding_box()
    _c = tuple((_rb[k] + _rb[k + 3]) / 2 for k in range(3))
    img, _ = render.render(objs([p for p in ph if p.name.startswith(('shift', 'feed roller'))],
                                clip=geo.box(_c[0] - 15, _c[0] + 25, _c[1] - 45, _c[1] + 45, _c[2] - 45, _c[2] + 45)),
                           ((_c[0] + 500, _c[1] - 300, _c[2] + 150), _c), W=1800, H=1500)
    save(img, 'hrocker', crop=True)
    # rev. 0.9c: the escapement, at rest and at back-a-letter (w = 8)
    import escape as ESCM
    _T = 5.053 * math.radians(6.0); _c0 = P.CAR_X_START - 60 * _T
    for _nm, _st, _eye in (('escapement', PT.State(car=_c0, esc_mem=8), ((-70, 40, 150), (0, 116, 70))),
                           ('escapement_back', PT.State(car=_c0 + 5.053 * math.radians(6 * 8 + ESCM.M_PLAY), pressed={47: 1.0}, esc_mem=8),
                            ((-60, 20, 10), (0, 116, 66)))):
        _ps = [p for p in PT.build(_st) if p.group == 'esc' and p.name not in ('escapement bracket', 'rocker bracket') and
               'rocker' not in p.name and 'link' not in p.name]
        img, _ = render.render(objs(_ps), _eye, W=1600, H=1300)
        save(img, _nm, crop=True)
    # what the typist sees: before (rev. 0.7 rest: shuttle mid-way, ribbon at the line) and after
    EYE = ((0.0, -720.0, 460.0), (0.0, 0.0, P.ZP + 20))
    line = []
    for k in range(5):
        V, F = geo.to_arrays(geo.box(-150, 24, -0.6, -0.4, P.ZP - 0.5 + k * 1.6 * P.EM, P.ZP + 0.5 + k * 1.6 * P.EM))
        line.append((V, F, (220, 30, 30), 9000 + k))
    for name, st in (('view_before', PT.State(row=P.HOME_ROW, ribbon=1.0, car=P.CAR_X_START - 150)), ('view_after', PT.State(car=P.CAR_X_START - 150))):
        img, _ = render.render(objs(PT.build(st)) + line, EYE, W=2800, H=2000, persp=18)
        w, h = img.size
        save(img.crop((int(w * 0.28), int(h * 0.08), int(w * 0.74), int(h * 0.47))), name)
    # rev. 0.12: the case
    img, _ = render.render(objs(parts, case=True), ((-560, -760, 640), (0, -140, 120)), W=2000, H=1500); save(img, 'case_iso_front')
    img, _ = render.render(objs(parts, case=True), ((640, 680, 600), (0, -80, 130)), W=2000, H=1500); save(img, 'case_iso_back')
    img, _ = render.render(objs(parts, case=True), ((0.0, -720.0, 460.0), (0, -150, 140)), W=2000, H=1400, persp=30); save(img, 'case_typist')
    _cp = [p for p in parts if p.group == 'case' and (p.name.startswith(('case keyboard deck', 'case tower', 'case top tower', 'case device', 'case star grille'))
                                                        or p.name.startswith('cap ') or p.name.startswith('stem '))]
    img, _ = render.render(objs([p for p in parts if p.group == 'case' and p.name.startswith('case keyboard deck')], case=True),   # rev. 0.17: the fascia is the deck's
                           ((0, -420, 160), (0, -236, 107)), W=2400, H=700, light=(-0.2, -0.8, 0.5)); save(img, 'case_fascia', crop=True)
    img, _ = render.render(objs([p for p in parts if p.name == 'case device relief'], case=True), ((-201, -300.5, 600), (-201, -300.5, 140), (0, 1, 0)),
                           W=1400, H=1400, light=(-0.3, 0.3, 0.9)); save(img, 'case_device', crop=True)
    # rev. 0.14: the relief at a slant, to show it is a relief
    img, _ = render.render(objs([p for p in parts if p.name == 'case device relief' or p.name.startswith('case top tower -1')], case=True),
                           ((-201, -420, 300), (-201, -300.5, 140)), W=1400, H=1000, light=(-0.4, -0.5, 0.8)); save(img, 'case_device_slant', crop=True)

    progress.note(f'Рисунки готовы за {time.time() - t0:.0f} с')


if __name__ == '__main__':
    run(view_parts(), sys.argv[1])
