FONT=fonts/AlcarinTengwar-Regular.otf
# rev. 0.18d: every step runs through tools/memorun.py: it is skipped when nothing it read has changed (TPM_MEMO=0: run
# everything); PYRAW runs a script as it is
PYRAW=python3 -I -u
PY=$(PYRAW) $(CURDIR)/tools/memorun.py
# rev. 0.16b: the layout of the repository is in tools/paths.py; the document's LaTeX made by the tools goes to $(T)
VERSION=0.26
T=docs/src/gen
DOC=docs/tpm2-design-$(VERSION)
# full chain from the font to the PDF (and its HTML twin), the STL files and the web page; `make clean all` rebuilds everything
# a step that fails leaves no result behind: the next make must not take it for a fresh one
.DELETE_ON_ERROR:

all: $(DOC).pdf $(DOC).html web gen/model/base_check.json gen/model/hidden.txt step-check

data/codes.json: tools/font/measure.py tools/font/inventory.py tools/font/measure_helpers.py $(FONT)
	$(PY) tools/font/measure.py $(FONT) data
data/strokes.json: tools/font/strokes.py data/codes.json
	$(PY) tools/font/strokes.py $(FONT) data data/strokes.json
gen/shuttle/analysis.json: data/codes.json tools/shuttle/analysis.py
	$(PY) tools/shuttle/analysis.py data gen
gen/shuttle/analysis_fdm.json: tools/fdm/analysis_fdm.py
	$(PY) tools/fdm/analysis_fdm.py gen
gen/shuttle/stats.json: data/codes.json data/strokes.json gen/shuttle/analysis.json gen/shuttle/analysis_fdm.json tools/shuttle/gen_shuttle.py tools/shuttle/layout.py tools/font/inventory.py
	$(PY) tools/shuttle/gen_shuttle.py $(FONT) data gen
gen/fdm/fdmsim.json: tools/fdm/fdmsim.py data/codes.json
	$(PY) tools/fdm/fdmsim.py $(FONT) data gen
gen/fdm/fdmsim_thick.json: tools/fdm/fdmsim_thick.py tools/font/thicken.py data/codes.json
	$(PY) tools/fdm/fdmsim_thick.py $(FONT) data gen
gen/fdm/fdm_panel.png: tools/fdm/fdmpanel.py
	$(PY) tools/fdm/fdmpanel.py $(FONT) gen/fdm/fdm_panel.png
gen/fdm/fdm_panel2.png: tools/fdm/fdmpanel2.py tools/font/thicken.py
	$(PY) tools/fdm/fdmpanel2.py $(FONT) gen/fdm/fdm_panel2.png
gen/fdm/stamps/stamps.json: gen/shuttle/stats.json tools/fdm/stamps.py tools/font/thicken.py tools/font/glyphgeom.py
	mkdir -p gen/fdm/stamps && $(PY) tools/fdm/stamps.py $(FONT) data gen gen/fdm/stamps
$(T)/tab_stamps.tex: gen/fdm/fdmsim.json gen/fdm/stamps/stamps.json tools/fdm/tables_fdm.py
	$(PY) tools/fdm/tables_fdm.py gen gen/fdm/stamps

MODEL_DEPS=gen/shuttle/stats.json tools/paths.py tools/model/*.py tools/shuttle/items.py tools/font/fontprof.py tools/font/fontsets.py tools/shuttle/layout.py \
  data/inscription.json data/device/device_regions.json data/feet.json data/fasteners.json
# rev. 0.12: the case's inscription (transcribed by the page's transcriber) and the device's colour regions
data/inscription.json: tools/case/inscription.py tools/web/transcribe.js
	$(PY) tools/case/inscription.py data/inscription.json
data/device/device_regions.json: tools/case/device.py data/device/nyankonyan_elvish_device_v12_rope.svg
	$(PY) tools/case/device.py data/device/nyankonyan_elvish_device_v12_rope.svg data/device/device_regions.json
# rev. 0.18e: the base's screw holes against its screws (the 12 screws missing in 0.17-0.18a would have failed it)
gen/model/base_check.json: data/feet.json data/fasteners.json tools/model/fasteners.py tools/model/supports.py tools/inspect/basecheck.py
	$(PYRAW) tools/inspect/basecheck.py $@
gen/model/model.json: $(MODEL_DEPS)
	$(PY) tools/model/build.py gen/model gen
# rev. 0.21a: what the list of allowed overlaps hides (tools/inspect/hidden.py): nothing may overlap more in motion than at rest
gen/model/hidden.txt: gen/model/model.json tools/inspect/hidden.py
	$(PY) tools/inspect/hidden.py > $@.tmp && mv $@.tmp $@ || { cat $@.tmp; rm -f $@.tmp; exit 1; }
# rev. 0.11: font sets of the shuttle (tools/font/fontsets.py): blocks, combs, checks, page data for every font
FONTSETS=alcarin hanno nenya miriel miriel-bold miriel-italic miriel-bolditalic racina pixel comixanesse annatar annatar-bold parmaite reformalized sindarin elfica eldamar telcontar telcontar-bold formal freemono miue hereno caslon noldor optime optime-diagon greifswalder tengwar3 tengwar4 mazarbul
FONT_REPORTS=$(foreach f,$(FONTSETS),gen/fonts/$(f)/report.json)
# rev. 0.18c: a set is rebuilt only when its own font changes (tools/font/fontsig.py: the font file and its entry in
# fontsets.py); after a change of the blocks, combs, print point or the sets' code: make fonts-rebuild [SETS="..."]
FONT_FILES=$(wildcard fonts/*.otf fonts/*.ttf fonts/sets/*.ttf fonts/sets/*.otf)
gen/fonts/sigs.stamp: tools/font/fontsets.py $(FONT_FILES) tools/font/fontsig.py
	$(PY) tools/font/fontsig.py gen/fonts && touch $@
gen/fonts/%/font.sig: gen/fonts/sigs.stamp ;
gen/fonts/%/report.json: gen/fonts/%/font.sig | gen/model/model.json
	TPM_FONT=$* $(PY) tools/model/fontset.py gen/fonts
SETS?=$(FONTSETS)
fonts-rebuild:
	rm -f $(foreach f,$(SETS),gen/fonts/$(f)/report.json)
	$(MAKE) $(foreach f,$(SETS),gen/fonts/$(f)/report.json)
# rev. 0.23a: only the shapes of the sets made again (STL, web.bin, marks.json), not their checks: a change of the numbers on them
fonts-shapes:
	for f in $(SETS); do TPM_FONT=$$f $(PYRAW) tools/model/fontset.py gen/fonts --shapes || exit 1; done
$(T)/tab_fonts.tex: $(FONT_REPORTS) tools/model/fonttab.py
	$(PY) tools/model/fonttab.py gen
fonts: $(FONT_REPORTS)
gen/model/freq.json: tools/model/freq.py tools/shuttle/layout.py data/freq_books.json
	$(PY) tools/model/freq.py gen/model/freq.json
$(T)/freq_num.tex: gen/model/freq.json tools/model/freqtab.py tools/shuttle/layout.py
	$(PY) tools/model/freqtab.py gen
gen/model/motor.json: gen/model/model.json gen/model/freq.json tools/model/motor.py
	$(PY) tools/model/motor.py gen/model/motor.json
gen/model/whiffle.json: tools/model/whiffle.py tools/model/params.py
	$(PY) tools/model/whiffle.py gen/model/whiffle.json
gen/model/links.json: tools/model/links.py tools/model/params.py
	$(PY) tools/model/links.py gen/model/links.json
gen/model/visibility.json: gen/model/model.json tools/model/visibility.py
	$(PY) tools/model/visibility.py gen/model/visibility.json gen
$(T)/tab_model_buy.tex: gen/model/model.json gen/model/motor.json gen/model/whiffle.json gen/model/links.json gen/model/visibility.json tools/model/tables.py
	$(PY) tools/model/tables.py gen
$(T)/read_num.tex: gen/model/model.json gen/model/motor.json tools/model/readtab.py tools/model/reader.py
	$(PY) tools/model/readtab.py gen
gen/model/renders/read_head.png: gen/model/model.json tools/model/readrender.py
	$(PY) tools/model/readrender.py gen/model
# rev. 0.16: the change of the font ring, swept against the model
$(T)/ringswap_num.tex: gen/model/model.json tools/model/ringswap.py
	$(PY) tools/model/ringswap.py gen/model

# rev. 0.13: physics checks (docs/physics/physics_checks_spec.md): stage 1 -- joints, bodies, statics; stage 2 -- dynamics by node
PHYS=tools/physics
gen/physics/rest.npz: gen/model/model.json $(PHYS)/snapshot.py
	$(PY) $(PHYS)/snapshot.py
gen/physics/pairs.json: gen/physics/rest.npz $(PHYS)/candidates.py $(PHYS)/meshes.py
	$(PY) $(PHYS)/candidates.py
gen/physics/mass.json: gen/physics/rest.npz $(PHYS)/mass.py
	$(PY) $(PHYS)/mass.py
data/springs.json: $(PHYS)/springs.py gen/model/links.json gen/model/motor.json
	$(PY) $(PHYS)/springs.py
data/joints.json: gen/physics/pairs.json $(PHYS)/classify.py $(PHYS)/rules.py data/fasteners.json
	$(PY) $(PHYS)/classify.py
gen/physics/stage1.json: data/joints.json data/springs.json gen/physics/mass.json $(PHYS)/stage1.py $(PHYS)/stage1_run.py $(PHYS)/contactgeo.py
	$(PY) $(PHYS)/stage1_run.py
$(T)/tab_stage1.tex: gen/physics/stage1.json gen/physics/held.json
# rev. 0.26: a part that nothing holds stops the build
gen/physics/held.json: gen/physics/stage1.json gen/model/model.json $(PHYS)/held.py
	$(PY) $(PHYS)/held.py gen/physics/held.json
gen/physics/node_c.json: gen/physics/mass.json gen/model/links.json gen/model/motor.json $(PHYS)/node_c.py
	$(PY) $(PHYS)/node_c.py
gen/physics/node_d.json: gen/physics/mass.json gen/model/motor.json $(PHYS)/node_d.py
	$(PY) $(PHYS)/node_d.py
gen/physics/node_b.json: gen/physics/mass.json gen/physics/node_c.json gen/model/motor.json gen/model/links.json $(PHYS)/node_b.py
	$(PY) $(PHYS)/node_b.py
gen/physics/node_a.json: gen/physics/mass.json gen/model/links.json $(PHYS)/node_a.py
	$(PY) $(PHYS)/node_a.py
gen/physics/node_f.json: gen/physics/node_b.json $(PHYS)/node_f.py
	$(PY) $(PHYS)/node_f.py
gen/physics/node_e.json: gen/physics/node_b.json $(PHYS)/node_e.py
	$(PY) $(PHYS)/node_e.py
gen/physics/node_g.json: gen/physics/stage1.json gen/physics/node_c.json $(PHYS)/node_g.py
	$(PY) $(PHYS)/node_g.py
NODES=$(foreach n,c d b a f e g,gen/physics/node_$(n).json)
$(T)/tab_stage2.tex: $(NODES) $(PHYS)/stage2_tab.py
	$(PY) $(PHYS)/stage2_tab.py
# stage 2b (spec §5б): the nodes on the cycle shaft's real law; the variants and the proposed set (the author decides)
gen/physics/stage2b.json: $(NODES) gen/model/motor.json data/springs.json $(PHYS)/shaft.py $(PHYS)/stage2b.py
	$(PY) $(PHYS)/stage2b.py
$(T)/tab_stage2b.tex: gen/physics/stage2b.json
gen/physics/stage2b_variants.json: gen/physics/stage2b.json $(PHYS)/stage2b_variants.py
	$(PY) $(PHYS)/stage2b_variants.py
gen/physics/stage2b_package.json: gen/physics/stage2b.json $(PHYS)/stage2b_package.py
	$(PY) $(PHYS)/stage2b_package.py
# the variants and the proposed set were the record of the decision (taken in rev. 0.14, stage 2b): built on demand only
# rev. 0.16: the nasal bar reads k_bar in its own cycle -- does the sheet go down by the blow?
$(T)/bar_timing.tex: gen/physics/mass.json data/springs.json $(PHYS)/bar_timing.py tools/model/heightblock.py
	$(PY) $(PHYS)/bar_timing.py
physics: $(T)/tab_stage1.tex $(T)/tab_stage2.tex $(T)/tab_stage2b.tex $(T)/bar_timing.tex

TEX_IN=$(T)/tab_stage1.tex $(T)/tab_stage2.tex $(T)/tab_stage2b.tex $(T)/bar_timing.tex $(T)/ringswap_num.tex $(T)/asm_num.tex $(T)/tab_fonts.tex \
  $(T)/freq_num.tex gen/shuttle/stats.json gen/fdm/fdmsim_thick.json gen/fdm/fdm_panel.png gen/fdm/fdm_panel2.png $(T)/tab_stamps.tex \
  $(T)/tab_model_buy.tex $(T)/read_num.tex gen/model/renders/read_head.png gen/model/renders/pictures.stamp
# rev. 0.18c: the model's pictures (tools/docs/modelpictures.py), apart from the model's build
gen/model/renders/pictures.stamp: gen/model/model.json tools/docs/modelpictures.py
	$(PY) tools/docs/modelpictures.py gen/model && touch $@
# rev. 0.16b: LaTeX runs in docs/src and keeps its own files in docs/src/build (three runs: a fresh build settles the
# contents and the references on the third); the PDF goes to docs/
$(DOC).pdf: docs/src/main.tex docs/src/preamble.tex $(TEX_IN)
	@mkdir -p docs/src/build && cd docs/src && rm -f build/main.pdf && \
	  for i in 1 2 3; do \
	    printf '[PDF] XeLaTeX · проход %s/3 · журнал docs/src/build/main.log\n' "$$i"; \
	    xelatex -interaction=nonstopmode -halt-on-error -file-line-error -output-directory=build main.tex || exit $$?; \
	  done
	cp docs/src/build/main.pdf $@
	@printf '[PDF] Готово · %s\n' '$@'
# the same text as a web page with the pictures beside it (docs/html/): the figures drawn by LaTeX become SVG
$(DOC).html: $(DOC).pdf tools/docs/tex2html.py
	$(PY) tools/docs/tex2html.py docs/src $@
doc: $(DOC).pdf $(DOC).html
# rev. 0.16b: GitHub Pages (the branch gh-pages): the model's page at the top, the document in doc/ (tools/docs/pages.py);
# the branch is checked out beside the repository, committing and pushing it is left to the author
PAGES?=../$(notdir $(CURDIR))-pages
pages: $(DOC).html gen/web/tpm2-model.html gen/web/tpm2-assembly-data.js
	test -d $(PAGES) || git worktree add $(PAGES) gh-pages
	$(PYRAW) tools/docs/pages.py $(PAGES)        # writes outside the repository: not through memorun

gen/web/model.json: gen/model/model.json gen/model/motor.json tools/model/webexport.py
	mkdir -p gen/web && $(PY) tools/model/webexport.py gen/web/model.json
# the page and its data file tpm2-model-data.js; `make web-single` gives one self-contained file instead
WEB_SRC=tools/web/page.html tools/web/i18n.js tools/web/messages.json tools/web/check_i18n.py tools/web/transcribe.js tools/web/sound.js tools/web/viewer.js tools/web/viewer.css tools/web/build_page.py gen/web/sound.json
# rev. 0.16b: the sound of the machine on the model page, from the model and the physics (tools/web/sound.py)
gen/web/sound.json: tools/web/sound.py gen/physics/stage2b.json gen/physics/mass.json gen/physics/node_c.json gen/physics/node_d.json
	$(PY) tools/web/sound.py gen/web/sound.json
gen/model/numbers.json: gen/model/model.json ;
gen/web/tpm2-model.html: gen/web/model.json gen/model/numbers.json $(WEB_SRC) $(FONT_REPORTS)
	$(PY) tools/web/build_page.py gen/web/model.json tools/web gen/web/tpm2-model.html
gen/web/tpm2-model-single.html: gen/web/model.json $(WEB_SRC) $(FONT_REPORTS)
	$(PY) tools/web/build_page.py gen/web/model.json tools/web gen/web/tpm2-model-single.html --single
web: gen/web/tpm2-model.html gen/web/tpm2-assembly-data.js
# rev. 0.16b: the order of assembly (tools/assembly): the paths of every part out of the finished machine (facts.py,
# about 4 minutes on 2 cores; kept in gen/assembly/facts.json with the md5 of the model and the code, so it is computed
# again only when they change), the order (plan.py, about 2 minutes), its independent check (verify.py, under a minute)
# and the page gen/web/tpm2-assembly.html with its script and data (webdata.py); the page uses tpm2-model-data.js
ASM_SRC=tools/assembly/meshes.py tools/assembly/geom.py
gen/assembly/facts.json: gen/web/model.json $(ASM_SRC) tools/assembly/facts.py
	mkdir -p gen/assembly && $(PY) tools/assembly/facts.py gen/web gen/assembly/facts.json
gen/assembly/seats.json: gen/assembly/facts.json tools/assembly/seats.py
	$(PY) tools/assembly/seats.py gen/web gen/assembly/facts.json gen/assembly/seats.json
gen/assembly/plan.json: gen/assembly/facts.json gen/assembly/seats.json data/joints.json $(ASM_SRC) tools/assembly/plan.py gen/model/bores.json
	$(PY) tools/assembly/plan.py gen/web gen/assembly/facts.json gen/assembly/plan.json
# rev. 0.20: the way in of every step as the page shows it, tried by volume; steps put earlier where a way was closed
# (ways.py); the check of that order (verify.py); then every operation of the finished page played and measured again
# (pathaudit.py). An order started from the last one (plan.py: warm) in which a way is closed is made again from nothing
gen/assembly/order.json: gen/assembly/plan.json gen/model/bores.json tools/assembly/ways.py
	$(PY) tools/assembly/ways.py gen/assembly/plan.json gen/assembly/order.json || \
	  { grep -q '"warm": true' gen/assembly/plan.json && \
	    TPM_COLD=1 $(PY) tools/assembly/plan.py gen/web gen/assembly/facts.json gen/assembly/plan.json && \
	    $(PY) tools/assembly/ways.py gen/assembly/plan.json gen/assembly/order.json; }
gen/assembly/verify.json: gen/assembly/order.json tools/assembly/verify.py
	$(PY) tools/assembly/verify.py gen/web gen/assembly/facts.json gen/assembly/order.json gen/assembly/verify.json
gen/web/tpm2-assembly-data.js: gen/assembly/order.json gen/assembly/verify.json gen/assembly/facts.json tools/assembly/webdata.py tools/assembly/pathaudit.py tools/web/assembly.html tools/web/assembly.js gen/model/printable.json gen/model/assembly.json
	$(PY) tools/assembly/webdata.py gen/web gen/assembly/order.json gen/assembly/verify.json tools/web
	$(PY) tools/assembly/pathaudit.py gen/web
assembly: gen/web/tpm2-assembly-data.js
$(T)/asm_num.tex: gen/web/tpm2-assembly-data.js
	@test -f $@
web-single: gen/web/tpm2-model-single.html
# readable geometry (plain integer arrays, one line per shape) for tools/web/compare_model.py only: built on demand,
# not kept (rev. 0.16b)
gen/web-plain/tpm2-model.html: gen/web/model.json $(WEB_SRC) $(FONT_REPORTS)
	mkdir -p gen/web-plain && $(PY) tools/web/build_page.py gen/web/model.json tools/web gen/web-plain/tpm2-model.html --plain
web-plain: gen/web-plain/tpm2-model.html
# rev. 0.21-0.23: the machine as STEP with true cylinders and curves (needs: pip install cadquery-ocp): the turned metal, all the
# other parts, then the whole machine in one file
step:
	$(PY) tools/step/stepout.py gen/step
	$(PY) tools/step/printed.py gen/step
	$(PY) tools/step/assembly.py gen/step
# rev. 0.23: the type blocks and code combs of every font set as STEP; some of them: make step-fonts SETS="..."
gen/step/fonts/%.json: gen/fonts/%/report.json tools/step/fontstep.py tools/step/exact.py tools/step/curves.py tools/step/shadow.py
	TPM_FONT=$* $(PY) tools/step/fontstep.py gen/step/fonts
step-fonts: $(foreach f,$(SETS),gen/step/fonts/$(f).json)
# rev. 0.23: the STEP files belong to the present model, or the build stops: made anew where OpenCascade is installed (what has not
# changed is skipped), only compared where it is not
step-check: gen/model/model.json $(FONT_REPORTS)
	@if $(PYRAW) -c 'import OCP' 2>/dev/null; then $(MAKE) --no-print-directory step step-fonts; \
	  else printf '[STEP] cadquery-ocp не установлен: файлы только сверяются\n'; fi
	$(PYRAW) tools/step/stale.py
stl: gen/fdm/stamps/stamps.json
model: $(T)/tab_model_buy.tex

# rev. 0.14: zip whose file names unpack on Android/Windows/macOS (tools/pack.py checks them)
pack:
	cd .. && $(PY) $(CURDIR)/tools/pack.py $(notdir $(CURDIR)) $(notdir $(CURDIR))-full.zip
clean:
	rm -rf gen/shuttle gen/fdm/*.json gen/fdm/*.png gen/model gen/web gen/web-plain gen/assembly/plan.json gen/assembly/verify.json gen/assembly/order.json $(T) docs/src/build docs/html/fig $(DOC).pdf $(DOC).html
.PHONY: all doc pages web web-single web-plain stl step step-fonts step-check fonts-rebuild fonts-shapes model physics pack clean assembly
