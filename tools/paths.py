"""rev. 0.16b: where the repository keeps what -- one place for the paths of the tools.

Importing this module also puts every folder of tools/ on sys.path: the tools import each other by bare names
(`import thicken`, `import params`, `import units`), wherever they lie.

  data/                 inputs: the font's codes and strokes, joints and springs of the physics, device, frequencies
  fonts/                fonts (the document's and the font sets')
  docs/                 the document: PDF and HTML at the top, physics notes in docs/physics/
  docs/src/             the document's LaTeX sources; docs/src/gen/ -- the LaTeX made by the tools (tables, numbers,
                        figures); docs/src/build/ -- LaTeX's own files (not kept)
  gen/shuttle/          analysis of the codes and the shuttle (analysis*.json, stats.json)
  gen/fdm/              printing of the type (fdmsim*.json, panels); gen/fdm/stamps/ -- the test stamps (STL, PNG)
  gen/model/            the model: model.json, the assembly, STL (stl/ printed, stl_cut/, stl_buy/), renders/, and the
                        reports of its checks and calculations (contacts, strike, height, read, links, whiffle, motor,
                        frequencies, visibility, ring change)
  gen/model_cache/      caches of the build (fcache.py)
  gen/fonts/<set>/      the font sets
  gen/physics/          physics checks; img/ -- pictures, log/ -- logs
  gen/web/              the model's page
"""
import os
import sys

TOOLS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TOOLS)
DATA = os.path.join(ROOT, 'data')
FONTS_DIR = os.path.join(ROOT, 'fonts')
DOCS = os.path.join(ROOT, 'docs')
DOC_SRC = os.path.join(DOCS, 'src')
TEX = os.path.join(DOC_SRC, 'gen')
GEN = os.path.join(ROOT, 'gen')
SHUTTLE = os.path.join(GEN, 'shuttle')
FDM = os.path.join(GEN, 'fdm')
STAMPS = os.path.join(FDM, 'stamps')
MODEL = os.path.join(GEN, 'model')
RENDERS = os.path.join(MODEL, 'renders')
CACHE = os.path.join(GEN, 'model_cache')
FONTSETS = os.path.join(GEN, 'fonts')
PHYS = os.path.join(GEN, 'physics')
PHYS_IMG = os.path.join(PHYS, 'img')
PHYS_LOG = os.path.join(PHYS, 'log')
WEB = os.path.join(GEN, 'web')

SUBDIRS = ('font', 'shuttle', 'fdm', 'case', 'model', 'physics', 'web', 'docs')
for _d in SUBDIRS:
    _p = os.path.join(TOOLS, _d)
    if _p not in sys.path:
        sys.path.append(_p)


def tex(name):
    """A LaTeX file made by the tools for the document."""
    os.makedirs(TEX, exist_ok=True)
    return os.path.join(TEX, name)


def out(folder, name):
    """A generated file in one of the folders above (the folder is made if missing)."""
    os.makedirs(folder, exist_ok=True)
    return os.path.join(folder, name)
