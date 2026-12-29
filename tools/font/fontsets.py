"""rev. 0.11: font sets of the shuttle. Every set is 11 type blocks and 11 code combs made from one font by the same
chain (tools/font/fontprof.py measures the font, tools/model/fontset.py builds and checks the set); the rest of the machine
is common. Alcarin is the design font: the document, the keycaps and every model check use it.
Fonts that do not fit the machine as it is (tools/font/fontprof.py says why):
  * rev. 0.11: Dan Smith's layout is read now (fontprof.raw_ds: the keymap, the axes from the tehtar's four widths);
    Annatar Italic and Bold Italic do not fit (letters 22 u wide, stems 8 mm under the line), Balgruf uses its own
    map (its axes come out left of the letters), Teleri is "all rights reserved" (not put into the repository);
  * rev. 0.11: CSUR fonts without mark anchors are read too (fontprof.raw_shaped: HarfBuzz shapes letter + tehta and
    the font's own placement gives the axis; where the font gives none, the outline does);
  * Tengwar Artano: its stems reach 7 mm under the line and its letters are up to 21 u wide; it fits only at 0.6 of
    Alcarin's size;
  * Oz's Wizard: lacks 14 of the machine's signs, among them the nasal bars, the dot below and the quotes, and is
    donationware (not put into the repository)."""
# no: the set's number, debossed into its type blocks after the block's own (1320-07; Alcarin, the machine's own set: none).
# A number once given stays: a new set takes the next one.
FONTSETS = [
    dict(id='alcarin', no=0, file='fonts/AlcarinTengwar-Regular.otf', name='Alcarin Tengwar', author='Toshi Omagari', lic='OFL'),
    dict(id='hanno', no=1, file='fonts/sets/TengwarHanno.ttf', name='Tengwar Hanno', author='Shankar Sivarajan (по Baloo 2)', lic='OFL'),
    dict(id='nenya', no=2, file='fonts/sets/TengwarNenya.ttf', name='Tengwar Nenya', author='Shankar Sivarajan', lic='—'),
    dict(id='miriel', no=3, file='fonts/sets/TengwarMiriel.ttf', name='Tengwar Miriel', author='Shankar Sivarajan (по Tellepsalinnacontar)', lic='—'),
    dict(id='miriel-bold', no=4, file='fonts/sets/TengwarMiriel-Bold.ttf', name='Tengwar Miriel Bold', author='Shankar Sivarajan', lic='—'),
    dict(id='miriel-italic', no=5, file='fonts/sets/TengwarMiriel-Ital.ttf', name='Tengwar Miriel Italic', author='Shankar Sivarajan', lic='—'),
    dict(id='miriel-bolditalic', no=6, file='fonts/sets/TengwarMiriel-BoldItalic.ttf', name='Tengwar Miriel Bold Italic', author='Shankar Sivarajan', lic='—'),
    dict(id='racina', no=7, file='fonts/sets/TengwarRacina.ttf', name='Tengwar Racina', author='Shankar Sivarajan (по Tengwar Gothika)', lic='—'),
    dict(id='pixel', no=8, file='fonts/sets/TengwarPixel.ttf', name='Tengwar Pixel', author='Shankar Sivarajan', lic='—'),
    dict(id='comixanesse', no=9, file='fonts/sets/TengwarComixanesse.ttf', name='Tengwar Comixanesse', author='Shankar Sivarajan', lic='—'),
    # rev. 0.11: Dan Smith's layout, axes estimated (fontprof.raw_ds)
    dict(id='annatar', no=10, file='fonts/sets/TengwarAnnatar.ttf', name='Tengwar Annatar', author='Johan Winge', lic='—', ds=True),
    dict(id='annatar-bold', no=11, file='fonts/sets/TengwarAnnatarBold.ttf', name='Tengwar Annatar Bold', author='Johan Winge', lic='—', ds=True),
    dict(id='parmaite', no=12, file='fonts/sets/Parmaite.ttf', name='Tengwar Parmaitë', author='Måns Björkman', lic='—', ds=True),
    dict(id='reformalized', no=13, file='fonts/sets/Tengwar-Reformalized.ttf', name='Tengwar Reformalized', author='Jakob Teuber', lic='—', ds=True),
    # rev. 0.12: Dan Smith's own Tengwar Sindarin (postcard-ware, non-commercial use only; see its README)
    dict(id='sindarin', no=14, file='fonts/sets/TengwarSindarin.ttf', name='Tengwar Sindarin', author='Daniel Steven Smith',
         lic='postcard-ware, некоммерч.', ds=True),
    # rev. 0.14: Enrique Mombello's Tengwar Elfica (Dan Smith's layout; personal / non-commercial use, see its PDF;
    # Elfica-A is a supplement of alternates for Elfica and is not a set of its own)
    dict(id='elfica', no=15, file='fonts/sets/Elfica.ttf', name='Tengwar Elfica', author='Enrique Mombello', lic='личн., некоммерч.', ds=True),
    # rev. 0.11: CSUR without mark anchors, the axes from shaping (fontprof.raw_shaped, HarfBuzz)
    dict(id='eldamar', no=16, file='fonts/sets/Eldamar.ttf', name='Eldamar', author='Måns Björkman', lic='OFL', shaped=True),
    # rev. 0.12: Tengwar Telcontar (CSUR, Graphite only: HarfBuzz places no marks, the axes come from the outlines)
    dict(id='telcontar', no=17, file='fonts/sets/TengwarTelcontar.ttf', name='Tengwar Telcontar', author='Johan Winge', lic='GPL 3 + font exception', shaped=True),
    dict(id='telcontar-bold', no=18, file='fonts/sets/TengwarTelcontar-Bold.ttf', name='Tengwar Telcontar Bold', author='Johan Winge',
         lic='GPL 3 + font exception', shaped=True),
    dict(id='formal', no=19, file='fonts/sets/TengwarFormalCSUR.ttf', name='Tengwar Formal CSUR', author='Michał Nowakowski', lic='—', shaped=True),
    dict(id='freemono', no=20, file='fonts/sets/FreeMonoTengwar-embedding.ttf', name='FreeMono Tengwar', author='GNU FreeFont', lic='GPL + font exception', shaped=True),
    dict(id='miue', no=21, file='fonts/sets/miue.ttf', name='miue serif', author='—', lic='—', shaped=True),
    # rev. 0.17: nine fonts from the font workshop (preflight on 0.16i: every outline in the hammer's window, the codes in
    # range, the reading and a strike of every cell checked). Dan Smith's layout, read as the others:
    dict(id='hereno', no=22, file='fonts/sets/TengwarHereno.ttf', name='Tengwar Hereno', author='Paulo A. Otto, Ronald Kyrmse', lic='—', ds=True),
    dict(id='caslon', no=23, file='fonts/sets/ElbicCaslon.ttf', name='Elbic Caslon', author='Peter Wiegel', lic='OFL / GPL + font exception', ds=True),
    dict(id='noldor', no=24, file='fonts/sets/TengwarNoldor.ttf', name='Tengwar Noldor', author='Daniel Steven Smith',
         lic='postcard-ware, некоммерч.', ds=True),
    dict(id='optime', no=25, file='fonts/sets/TengwarOptime.ttf', name='Tengwar Optime', author='Peter Wiegel', lic='OFL / GPL + font exception', ds=True),
    dict(id='optime-diagon', no=26, file='fonts/sets/TengwarOptimeDiagon.ttf', name='Tengwar Optime Diagon', author='Peter Wiegel',
         lic='OFL / GPL + font exception', ds=True),
    dict(id='greifswalder', no=27, file='fonts/sets/GreifswalderTengwar.ttf', name='Greifswalder Tengwar', author='Peter Wiegel',
         lic='OFL / GPL + font exception', ds=True),
    # ... and three in layouts of their own: the workshop's reviewed maps (data/legacy-glyph-maps.json, legacy_map.py)
    dict(id='tengwar3', no=28, file='fonts/sets/Tengwar3.ttf', name='Tengwar № 3', author='Paulo A. Otto', lic='свободно (READ_ME)', legacy=True),
    dict(id='tengwar4', no=29, file='fonts/sets/Tengwar4.ttf', name='Tengwar № 4', author='Paulo A. Otto', lic='свободно (READ_ME)', legacy=True),
    dict(id='mazarbul', no=30, file='fonts/sets/Mazarbul.ttf', name='Tengwar Mazarbul', author="Redruth's Basement Software",
         lic='freeware (с Readme)', legacy=True),
]
BY_ID = {f['id']: f for f in FONTSETS}
assert len({f['no'] for f in FONTSETS}) == len(FONTSETS)
