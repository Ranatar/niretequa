"""rev. 0.18d: the builders' parts kept between runs (gen/rcache/builders.sqlite).

parts.build() calls 21 builders (frame, keyboard, levers, ..., carriage_motor); each makes its parts from a few fields
of the State and from constants. Within a run parts._memo_call already keeps what a builder made for the values of the
fields it read. This module keeps the same thing between runs, so that a builder whose code and constants did not change
is not run again: its parts come back from the disk (the meshes as they were built, vertex for vertex).

The key of a builder's result is made of:
  * the builder's fingerprint: the bytecode of the builder and of every function it can reach (found through the names
    its code uses: module globals, attributes of the project's modules, functions in containers, defaults, closures),
    and the values of every constant those names reach (numbers, strings, tables, arrays, meshes by their mesh key).
    Line numbers do not enter it: moving code does not change it; changing a number, a function body, a table does;
  * the State fields the builder read and their values (as parts._memo_call keeps them);
  * the TPM_* environment variables;
  * the geometry library's version.
Files a builder opens while it runs (the glyph cache, data tables) are listed in the entry with their md5; an entry
whose files changed is not used.

Conservative by construction: a name the code uses that the fingerprint cannot read safely (an object with no stable
value) makes the builder uncacheable (it is run every time, as before). Private mutable containers of a module
(a name starting with '_' that holds a dict, list or set) are taken for caches when empty at the first fingerprint and
left out; a non-empty one is hashed by value.

A part's printable (a closure that lays the part out for printing) cannot be kept: a kept part gets a stand-in that,
when called (only build.py's export calls it, in the state at rest), runs the builder once and calls the real one.

TPM_RCACHE=0 turns it off (with the other stores of tools/rcache.py); TPM_BMEMO=0 turns off only this one."""
import os, sys, io, hashlib, pickle, sqlite3, types, zlib, builtins
from collections import OrderedDict
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
TOOLS = os.path.join(ROOT, 'tools')
DB = os.path.join(ROOT, 'gen', 'rcache', 'builders.sqlite')
ON = os.environ.get('TPM_RCACHE', '1') != '0' and os.environ.get('TPM_BMEMO', '1') != '0'
STATS = dict(hits=0, miss=0, uncacheable=0, saved=0, meshes_new=0)


class Uncacheable(Exception):
    pass


def _libver():
    try:
        from importlib.metadata import version
        return version('manifold3d')
    except Exception:
        return ''


def _project_module(m):
    f = getattr(m, '__file__', None)
    return bool(f) and os.path.abspath(f).startswith(TOOLS + os.sep)


# ------------------------------------------------------------------ fingerprints
def _code_digest(co, h):
    h.update(co.co_code)
    h.update(repr(co.co_names).encode())
    h.update(repr(co.co_varnames).encode())
    h.update(repr(co.co_freevars).encode())
    for c in co.co_consts:
        if isinstance(c, types.CodeType):
            _code_digest(c, h)
        else:
            h.update(_const_repr(c).encode())


def _const_repr(c):
    """a constant's repr that does not depend on the order of a set (hash randomization)"""
    if isinstance(c, frozenset):
        return 'frozenset{' + ','.join(sorted(_const_repr(x) for x in c)) + '}'
    if isinstance(c, tuple):
        return '(' + ','.join(_const_repr(x) for x in c) + ')'
    return repr(c)


_GL = {'LOAD_GLOBAL', 'LOAD_NAME', 'STORE_GLOBAL', 'DELETE_GLOBAL', 'LOAD_FROM_DICT_OR_GLOBALS'}
_AT = {'LOAD_ATTR', 'LOAD_METHOD', 'LOAD_SUPER_ATTR', 'IMPORT_FROM', 'STORE_ATTR'}


def _code_names(co, gl, at, imp):
    """names the code loads as globals, as attributes, and the modules it imports"""
    import dis
    for ins in dis.get_instructions(co):
        if ins.opname in _GL:
            gl.add(ins.argval)
        elif ins.opname in _AT:
            at.add(ins.argval)
        elif ins.opname == 'IMPORT_NAME':
            imp.add(ins.argval)
    for c in co.co_consts:
        if isinstance(c, types.CodeType):
            _code_names(c, gl, at, imp)


class _FP:
    def __init__(self):
        self.h = hashlib.md5()
        self.funcs = []          # functions to walk
        self.seen = set()        # ids of walked functions / containers
        self.names = set()       # every name the reached code uses
        self.mods = {}           # project modules reached: name -> module
        self.done_attr = set()   # (module, name) already hashed
        self.keep = []           # objects whose ids are in seen (so the ids stay theirs)

    def value(self, v, depth=0):
        h = self.h
        if depth > 60:
            raise Uncacheable('too deep')
        if v is None or isinstance(v, (bool, int, float, complex, str, bytes)):
            h.update(type(v).__name__.encode()); h.update(repr(v).encode()); return
        if isinstance(v, (np.generic,)):
            h.update(repr(v).encode()); return
        if isinstance(v, np.ndarray):
            if v.dtype == object:
                for x in v.ravel():
                    self.value(x, depth + 1)
                return
            h.update(str(v.dtype).encode()); h.update(repr(v.shape).encode()); h.update(np.ascontiguousarray(v).tobytes()); return
        if isinstance(v, types.ModuleType):
            h.update(b'mod:'); h.update(v.__name__.encode())
            if _project_module(v):
                self.mods[v.__name__] = v
            return
        if isinstance(v, (types.FunctionType,)):
            h.update(b'fn:'); h.update(getattr(v, '__qualname__', '').encode())
            if id(v) not in self.seen:
                self.seen.add(id(v)); self.keep.append(v); self.funcs.append(v)
            return
        if isinstance(v, (types.BuiltinFunctionType, types.BuiltinMethodType)):
            h.update(b'bf:'); h.update(getattr(v, '__module__', '') .encode() if getattr(v, '__module__', None) else b'')
            h.update(getattr(v, '__qualname__', repr(v)).encode()); return
        if isinstance(v, types.MethodType):
            self.value(v.__func__, depth + 1); self.value(v.__self__, depth + 1); return
        if isinstance(v, type):
            h.update(b'cls:'); h.update(v.__module__.encode()); h.update(v.__qualname__.encode())
            mod = sys.modules.get(v.__module__)
            if mod is not None and _project_module(mod) and id(v) not in self.seen:
                self.seen.add(id(v)); self.keep.append(v)
                for k, x in sorted(vars(v).items()):
                    if k in ('__dict__', '__weakref__', '__doc__', '__module__', '__qualname__', '__slotnames__', '_abc_impl'):
                        continue
                    h.update(k.encode())
                    if isinstance(x, (staticmethod, classmethod)):
                        x = x.__func__
                    if isinstance(x, property):
                        for f in (x.fget, x.fset):
                            if f is not None:
                                self.value(f, depth + 1)
                        continue
                    try:
                        self.value(x, depth + 1)
                    except Uncacheable:
                        h.update(repr(type(x)).encode())
            return
        if isinstance(v, (list, tuple)):
            if id(v) in self.seen:
                h.update(b'@'); return
            self.seen.add(id(v)); self.keep.append(v)
            h.update(type(v).__name__.encode()); h.update(str(len(v)).encode())
            for x in v:
                self.value(x, depth + 1)
            return
        if isinstance(v, dict):
            if id(v) in self.seen:
                h.update(b'@'); return
            self.seen.add(id(v)); self.keep.append(v)
            h.update(b'dict'); h.update(str(len(v)).encode())
            try:
                items = sorted(v.items(), key=lambda kv: repr(kv[0]))
            except Exception:
                raise Uncacheable('dict keys')
            for k, x in items:
                self.value(k, depth + 1); self.value(x, depth + 1)
            return
        if isinstance(v, (set, frozenset)):
            h.update(b'set')
            for r in sorted(repr(x) for x in v):
                h.update(r.encode())
            return
        if isinstance(v, (range, slice)):
            h.update(repr(v).encode()); return
        tn = type(v).__module__ + '.' + type(v).__qualname__
        if tn.startswith('manifold3d'):
            if type(v).__name__ == 'Manifold':
                import rcache as RC
                h.update(b'M:'); h.update(RC.mesh_key(v).encode()); return
            if type(v).__name__ == 'CrossSection':
                h.update(b'CS:')
                for poly in v.to_polygons():
                    h.update(np.asarray(poly, np.float64).round(9).tobytes())
                return
            raise Uncacheable(tn)
        if tn.startswith('fontTools'):
            f = v if tn.endswith('.TTFont') else getattr(v, 'font', None)
            fn_ = getattr(getattr(getattr(f, 'reader', None), 'file', None), 'name', None)
            if not fn_ or not os.path.exists(fn_):
                raise Uncacheable(tn)
            h.update(b'font:'); h.update(tn.encode()); h.update(_file_md5(os.path.abspath(fn_)).encode())
            loc = getattr(v, 'location', None)
            if loc:
                self.value(dict(loc), depth + 1)
            return
        if tn.startswith('shapely'):
            h.update(v.wkb if hasattr(v, 'wkb') else tn.encode()); return
        if type(v) is object:                  # a sentinel
            h.update(b'sentinel'); return
        if tn == 'dataclasses._MISSING_TYPE' or tn == 'dataclasses._HAS_DEFAULT_FACTORY_CLASS' or tn == 'dataclasses._KW_ONLY_TYPE':
            h.update(tn.encode()); return
        if tn == 'dataclasses.Field':
            h.update(b'field'); self.value(v.name, depth + 1); self.value(v.default, depth + 1)
            self.value(v.default_factory, depth + 1); return
        if tn == 'functools.partial':
            self.value(v.func, depth + 1); self.value(v.args, depth + 1); self.value(v.keywords, depth + 1); return
        mod = sys.modules.get(type(v).__module__)
        if mod is not None and _project_module(mod) and hasattr(v, '__dict__'):
            self.value(type(v), depth + 1)
            if id(v) in self.seen:
                h.update(b'@'); return
            self.seen.add(id(v)); self.keep.append(v)
            self.value(dict(vars(v)), depth + 1)
            return
        if callable(v) and getattr(v, '__qualname__', None) and not (mod is not None and _project_module(mod)):
            h.update(b'lib:'); h.update(str(getattr(v, '__module__', '')).encode()); h.update(v.__qualname__.encode()); return
        r = repr(v)
        if ' at 0x' in r or ' object at ' in r:
            raise Uncacheable(tn)
        h.update(tn.encode()); h.update(r.encode())

    def func(self, f):
        self.nfunc = getattr(self, 'nfunc', 0) + 1
        h = self.h
        h.update(b'F:'); h.update(f.__module__.encode() if f.__module__ else b''); h.update(f.__qualname__.encode())
        _code_digest(f.__code__, h)
        self.value(f.__defaults__); self.value(f.__kwdefaults__)
        if f.__closure__:
            for c in f.__closure__:
                try:
                    self.value(c.cell_contents)
                except ValueError:
                    h.update(b'empty-cell')
        gl, at, imp = set(), set(), set()
        _code_names(f.__code__, gl, at, imp)
        self.names |= at
        g = f.__globals__
        gname = g.get('__name__', '')
        for n in sorted(gl):
            if n in g:
                self.global_value(gname, n, g[n])
        for n in sorted(imp):
            m = sys.modules.get(n)
            if m is None and os.path.exists(os.path.join(TOOLS, n.split('.')[0] + '.py')) or \
                    m is None and any(os.path.exists(os.path.join(TOOLS, d, n.split('.')[0] + '.py')) for d in os.listdir(TOOLS)
                                      if os.path.isdir(os.path.join(TOOLS, d))):
                import importlib
                try:
                    m = importlib.import_module(n)
                except Exception:
                    raise Uncacheable('import ' + n)
            if isinstance(m, types.ModuleType):
                self.value(m)
                for part in n.split('.')[1:]:
                    self.names.add(part)

    def global_value(self, modname, n, v):
        key = (modname, n)
        if key in self.done_attr:
            return
        self.done_attr.add(key)
        self.h.update(f'G:{modname}.{n}:'.encode())
        if n.startswith('_') and isinstance(v, (dict, list, set, OrderedDict)) and not isinstance(v, tuple):
            if len(v) == 0:
                self.h.update(b'cache'); return
        self.value(v)

    def run(self, f):
        self.value(f)
        while True:
            while self.funcs:
                self.func(self.funcs.pop())
            more = False
            for mn, m in list(self.mods.items()):
                d = vars(m)
                for n in sorted(self.names):
                    if n in d and (mn, n) not in self.done_attr:
                        self.global_value(mn, n, d[n]); more = True
            if not more and not self.funcs:
                break
        return self.h.hexdigest()


_FPS = {}


def fingerprint(fn):
    """the builder's fingerprint (None: it cannot be kept)"""
    r = _FPS.get(fn, False)
    if r is not False:
        return r
    try:
        r = _FP().run(fn)
    except (Uncacheable, RecursionError) as e:
        r = None
        if os.environ.get('TPM_BMEMO_DEBUG'):
            print(f'bmemo: {fn.__name__} cannot be kept: {e}', flush=True)
    _FPS[fn] = r
    return r


# ------------------------------------------------------------------ the store
_con = None


def _db():
    global _con
    if _con is None or _con[0] != os.getpid():
        os.makedirs(os.path.dirname(DB), exist_ok=True)
        c = sqlite3.connect(DB, timeout=120, isolation_level=None)
        c.execute('pragma journal_mode=wal')
        c.execute('pragma synchronous=off')
        c.execute('create table if not exists entry(k text primary key, v blob)')
        c.execute('create table if not exists mesh(k text primary key, v blob)')
        _con = (os.getpid(), c)
    return _con[1]


_MESHES = OrderedDict()           # key -> Manifold (the same object for the same key within a run)
_MESH_KEEP = 2000


def _arrays64(m):
    mm = m.to_mesh64()
    V = np.array(mm.vert_properties, np.float64)
    V = V.reshape(-1, V.shape[1] if V.ndim == 2 else 3)
    F = np.array(mm.tri_verts, np.uint64).reshape(-1, 3)
    mf = np.array(mm.merge_from_vert, np.uint64)
    mt = np.array(mm.merge_to_vert, np.uint64)
    return V, F, mf, mt


def _sorted(V, F, mf, mt):
    """vertices in lexicographic order, each triangle from its smallest index (orientation kept), triangles sorted:
    the arrays then depend on the geometry only, not on the order a boolean left them in"""
    if len(mf) or not len(V):
        return V, F, mf, mt
    order = np.lexsort(V.T[::-1])
    inv = np.empty(len(order), np.int64)
    inv[order] = np.arange(len(order))
    V2 = V[order]
    F2 = inv[F.astype(np.int64)]
    k = np.argmin(F2, axis=1)
    F2 = np.take_along_axis(F2, (k[:, None] + np.arange(3)[None, :]) % 3, 1)
    F2 = F2[np.lexsort(F2.T[::-1])]
    return V2, F2.astype(np.uint64), mf, mt


def _from64(V, F, mf, mt):
    from manifold3d import Manifold, Mesh64
    kw = dict(merge_from_vert=mf, merge_to_vert=mt) if len(mf) else {}
    return Manifold(Mesh64(vert_properties=np.ascontiguousarray(V, np.float64),
                           tri_verts=np.ascontiguousarray(F, np.uint64), **kw))


_CANON = None


def _canon_memo():
    global _CANON
    if _CANON is None:
        import rcache as RC
        _CANON = RC.IdMemo(probation=1500, keep=3000)
    return _CANON


def canon(m):
    """the mesh made anew from its vertices and triangles put in a canonical order (_sorted): the same object whether
    the builder ran here or its mesh was read back from the store, and whatever order the booleans that made it left
    the vertices in (they depend on the order meshes were made in a run). Checked: the canonical form of a canonical
    mesh is itself, array for array; a mesh shuffled gives the same canonical form. Without it a kept part differs
    from a built one in the order of its vertices (and volumes by 1e-13)."""
    if m is None or type(m).__name__ != 'Manifold':
        return m
    _canon_memo()

    def make(m):
        c = _from64(*_sorted(*_arrays64(m)))
        _CANON.seed(c, c)
        return c
    return _CANON.get(m, make)


def canon_parts(out):
    for p in out:
        p.mesh = canon(p.mesh)
        if getattr(p, 'cut', None) is not None:
            p.cut = canon(p.cut)


def _put_mesh(m):
    import rcache as RC
    k = RC.mesh_key(m)
    c = _db()
    if c.execute('select 1 from mesh where k=?', (k,)).fetchone() is None:
        V, F, mf, mt = _sorted(*_arrays64(m))
        d = dict(V=V, F=F.astype(np.uint32), mf=mf.astype(np.uint32), mt=mt.astype(np.uint32))
        c.execute('insert or ignore into mesh values(?,?)', (k, zlib.compress(pickle.dumps(d, protocol=5), 1)))
        STATS['meshes_new'] += 1
    _MESHES[k] = m
    _MESHES.move_to_end(k)
    while len(_MESHES) > _MESH_KEEP:
        _MESHES.popitem(last=False)
    return k


def _get_mesh(k):
    m = _MESHES.get(k)
    if m is not None:
        _MESHES.move_to_end(k)
        return m
    row = _db().execute('select v from mesh where k=?', (k,)).fetchone()
    if row is None:
        return None
    d = pickle.loads(zlib.decompress(row[0]))
    m = _from64(d['V'], d['F'].astype(np.uint64), d['mf'].astype(np.uint64), d['mt'].astype(np.uint64))
    import rcache as RC
    RC.seed_key(m, k)
    _canon_memo().seed(m, m)
    _MESHES[k] = m
    while len(_MESHES) > _MESH_KEEP:
        _MESHES.popitem(last=False)
    return m


# files opened by a builder while it runs
_OPENED = []
_real_open = builtins.open
_real_io_open = io.open


def _rec_open(file, mode='r', *a, **k):
    if _OPENED and isinstance(file, (str, bytes, os.PathLike)) and 'r' in mode and '+' not in mode:
        _OPENED[-1].add(os.path.abspath(os.fsdecode(file)))
    return _real_open(file, mode, *a, **k)


_MD5 = {}
# the glyph caches (tools/model/fcache.py) hold values that are functions of their keys and of the code that makes them
# (which the fingerprint walks): the files are rewritten when values are added, so they are not tracked; nor are this
# module's own stores
_SKIP = (os.path.join(ROOT, 'gen', 'model_cache') + os.sep, os.path.join(ROOT, 'gen', 'rcache') + os.sep)


def _file_md5(p):
    try:
        st = os.stat(p)
    except OSError:
        return None
    k = (p, st.st_mtime_ns, st.st_size)
    r = _MD5.get(k)
    if r is None:
        with _real_open(p, 'rb') as f:
            r = _MD5[k] = hashlib.md5(f.read()).hexdigest()
    return r


def _env():
    return tuple(sorted((k, v) for k, v in os.environ.items() if k.startswith('TPM_') and k not in ('TPM_BMEMO_DEBUG',)))


_KF = {}


def known_fields(fn):
    """the sets of State fields this builder (by its fingerprint) has been seen to read"""
    fp = fingerprint(fn)
    if fp is None:
        return []
    r = _KF.get(fp)
    if r is None:
        row = _db().execute('select v from entry where k=?', ('fields:' + fp,)).fetchone()
        r = _KF[fp] = pickle.loads(row[0]) if row else []
    return r


def add_fields(fn, fields):
    fp = fingerprint(fn)
    if fp is None:
        return
    c = _db()
    c.execute('begin immediate')
    try:
        row = c.execute('select v from entry where k=?', ('fields:' + fp,)).fetchone()
        fs = pickle.loads(row[0]) if row else []
        _KF[fp] = fs
        if fields not in fs:
            fs.append(fields)
            c.execute('insert or replace into entry values(?,?)', ('fields:' + fp, pickle.dumps(fs)))
        c.execute('commit')
    except Exception:
        c.execute('rollback')
        raise


def entry_key(fn, fields, values):
    fp = fingerprint(fn)
    if fp is None:
        return None
    r = repr(('v3', fp, fn.__name__, fields, values, _env(), _libver(), sys.version.split()[0]))
    if ' at 0x' in r:
        return None
    return hashlib.md5(r.encode()).hexdigest()      # repr, not pickle: a pickle depends on which objects are shared


class LazyPrintable:
    """stands in for a kept part's printable: runs the builder once when it is needed"""
    def __init__(self, resolve, attrs):
        self._resolve, self._attrs, self._real = resolve, attrs, None

    def _get(self):
        if self._real is None:
            self._real = self._resolve()
        return self._real

    def __call__(self, *a, **k):
        return self._get()(*a, **k)

    def __getattr__(self, n):
        if n.startswith('_') or n not in self._attrs:
            raise AttributeError(n)
        if self._attrs[n]:                     # a callable attribute: called later, resolved then
            return lambda *a, **k: getattr(self._get(), n)(*a, **k)
        return getattr(self._get(), n)


def load(fn, k, st, fields, Part):
    """the builder's parts kept under k (its writes to module tables done again), or None"""
    row = _db().execute('select v from entry where k=?', (k,)).fetchone()
    if row is None:
        return None
    try:
        e = _loads(row[0])
    except Exception:
        return None
    for p, md5 in e['files']:
        if _file_md5(p) != md5:
            return None
    res = {}
    import copy
    st2 = copy.deepcopy(st)

    def resolve_all():
        if 'out' not in res:
            res['out'] = fn(st2)
        return res['out']

    out = []
    for i, d in enumerate(e['parts']):
        d = dict(d)
        pr = d.pop('printable_attrs', None)
        if pr is not None:
            nm = d['name']

            def rp(i=i, nm=nm):
                q = resolve_all()[i]
                assert q.name == nm, (q.name, nm)
                return q.printable
            d['printable'] = LazyPrintable(rp, pr)
        out.append(Part(**d))
    _replay(e['ops'])
    return out, e['fields']


def save(k, out, fields, files, ops):
    import dataclasses
    parts = []
    for p in out:
        d = {f.name: getattr(p, f.name) for f in dataclasses.fields(p)}
        if set(vars(p)) - set(d):
            return False                       # attributes a kept part would not have
        pr = d.get('printable')
        if pr is not None:
            d['printable'] = None
            d['printable_attrs'] = {n: callable(getattr(pr, n)) for n in vars(pr)} if hasattr(pr, '__dict__') else {}
        parts.append(d)
    files = [p for p in files if not p.startswith(_SKIP)]
    blob = dict(parts=parts, fields=fields, ops=ops,
                files=sorted((p, _file_md5(p)) for p in files if _file_md5(p) is not None))
    try:
        b = _dumps(blob)
    except Exception as ex:
        if os.environ.get('TPM_BMEMO_DEBUG'):
            print('bmemo: not kept:', repr(ex)[:200], flush=True)
        return False
    _db().execute('insert or replace into entry values(?,?)', (k, b))
    STATS['saved'] += 1
    return True


# ------------------------------------------------------------------ what a builder leaves in module globals
# A few builders also write tables other code reads (parts.SPRING_ENDS, RET_WALL, WL, _GUIDE, sheaths._REST ...). A
# kept builder must leave them as a run would: the writes a run makes to the module-level dicts, lists and sets of the
# project's modules are recorded (shallow: a key added or replaced, items appended) and done again when the builder is
# kept. Caches (private names with 'cache' in them and the ones below) are left out: what is in them is made on demand.
_NOT_STATE = {('parts', '_MEMO'), ('parts', '_READS'), ('reader', '_cache'), ('typeblocks', '_slugs'), ('relief', '_fonts'),
              ('fcache', '_stores'), ('escsw', '_CAMSHAPE'), ('feet', '_DONE'), ('parts', '_cache')}


def _containers():
    out = []
    for mn, m in list(sys.modules.items()):
        if mn in ('bmemo', 'rcache', '__main__') or not isinstance(m, types.ModuleType) or not _project_module(m):
            continue
        for n, v in list(vars(m).items()):
            if n.startswith('__') or (mn, n) in _NOT_STATE or (n.startswith('_') and 'cache' in n.lower()):
                continue
            if type(v) in (dict, list, set, OrderedDict):
                out.append((mn, n, v))
            elif hasattr(v, '__dict__') and not isinstance(v, (type, types.ModuleType, types.FunctionType)):
                tm = sys.modules.get(type(v).__module__)
                if tm is not None and _project_module(tm):
                    out.append((mn, n, v))      # an object of the project (a glyph set): its attributes
    return out


class _DPickler(pickle.Pickler):
    def persistent_id(self, obj):
        if type(obj).__module__.startswith('manifold3d'):
            return ('M', id(obj))
        return None


def _dg(x):
    """a digest of a value's content (meshes by identity); None if it cannot be pickled"""
    if x is None or isinstance(x, (int, float, str, bool)):
        return repr(x)
    b = io.BytesIO()
    try:
        _DPickler(b, protocol=5).dump(x)
    except Exception:
        return None
    return hashlib.md5(b.getvalue()).digest()


def _modules():
    return [(mn, m) for mn, m in list(sys.modules.items())
            if mn not in ('bmemo', 'rcache', '__main__') and isinstance(m, types.ModuleType) and _project_module(m)]


def _snapshot():
    # the names of every module (a builder may set a module's global: typeblocks puts K_BAR, MARK_DY into data) and
    # the content of every table, a value at a time (typeblocks also puts the heights into the items of D.ITEMS)
    names = {mn: dict(vars(m)) for mn, m in _modules()}
    snap = []
    for mn, n, v in _containers():
        if isinstance(v, dict):
            info = {k: (x, _dg(x)) for k, x in v.items()}
        elif isinstance(v, list):
            info = [(x, _dg(x)) for x in v]
        elif isinstance(v, set):
            info = set(v)
        else:
            info = _dg(dict(vars(v)))
        snap.append((mn, n, v, info))
    return names, snap


def _diff(before):
    names0, before = before
    ops = []
    for mn, m in _modules():
        g0 = names0.get(mn)
        if g0 is None:
            continue                       # imported while the builder ran: made again by importing it
        for n, x in list(vars(m).items()):
            if n.startswith('__') or (mn, n) in _NOT_STATE or (n.startswith('_') and 'cache' in n.lower()):
                continue
            if n not in g0 or g0[n] is not x:
                if isinstance(x, types.ModuleType):
                    continue
                if type(x).__name__ == 'Manifold':
                    x = canon(x)
                    setattr(m, n, x)
                ops.append(('g', mn, n, None, x))
    seen = set()
    for mn, n, v, old in before:
        seen.add((mn, n))
        if isinstance(v, dict):
            for k, x in v.items():
                o = old.get(k)
                if o is None or o[0] is not x or o[1] is None or _dg(x) != o[1]:
                    if type(x).__name__ == 'Manifold':
                        x = canon(x)
                        v[k] = x
                    ops.append(('d', mn, n, k, x))
            for k in old:
                if k not in v:
                    ops.append(('del', mn, n, k, None))
        elif isinstance(v, list):
            if len(v) != len(old) or any(a is not o[0] or o[1] is None or _dg(a) != o[1] for a, o in zip(v, old)):
                ops.append(('l', mn, n, None, list(v)))
        elif isinstance(v, set):
            if v != old:
                ops.append(('s', mn, n, None, set(v) - old))
        else:
            d = dict(vars(v))
            if old is None or _dg(d) != old:
                ops.append(('o', mn, n, None, d))
    for mn, n, v in _containers():         # tables made while the builder ran (a module imported by it)
        if (mn, n) not in seen and (not isinstance(v, (dict, list, set)) or len(v)):
            ops.append(('new', mn, n, None, v if isinstance(v, (dict, list, set)) else dict(vars(v))))
    return ops


def _replay(ops):
    for op, mn, n, k, x in ops:
        m = sys.modules.get(mn)
        if m is None:
            import importlib
            m = importlib.import_module(mn)
        if op == 'g':
            setattr(m, n, x)
            continue
        c = getattr(m, n)
        if op == 'd':
            o = c.get(k)
            if isinstance(o, dict) and isinstance(x, dict):      # in place: others may hold the item
                o.clear(); o.update(x)
            elif isinstance(o, list) and isinstance(x, list):
                o[:] = x
            else:
                c[k] = x
        elif op == 'o':
            c.__dict__.update(x)
        elif op == 'del':
            c.pop(k, None)
        elif op == 'l':
            c[:] = x
        elif op == 's':
            c |= x
        elif op == 'new':
            if not isinstance(c, (dict, list, set)):
                c.__dict__.update(x)
            elif not c:
                if isinstance(c, dict):
                    c.update(x)
                elif isinstance(c, list):
                    c[:] = x
                else:
                    c |= x


class _Pickler(pickle.Pickler):
    def persistent_id(self, obj):
        if type(obj).__name__ == 'Manifold' and type(obj).__module__.startswith('manifold3d'):
            return ('M', _put_mesh(canon(obj)))
        return None


class _Unpickler(pickle.Unpickler):
    def persistent_load(self, pid):
        m = _get_mesh(pid[1])
        if m is None:
            raise KeyError(pid[1])
        return m


def _dumps(x):
    b = io.BytesIO()
    _Pickler(b, protocol=5).dump(x)
    return zlib.compress(b.getvalue(), 1)


def _loads(b):
    return _Unpickler(io.BytesIO(zlib.decompress(b))).load()


_PRIMED = []
_LASTOPS = []


def prime(fns):
    """the fingerprints of all builders, taken before any of them runs in this process (tables they fill as they run
    are then still as the modules made them)"""
    if not _PRIMED:
        _PRIMED.append(1)
        for f in fns:
            fingerprint(f)


def run_recorded(fn, st):
    """fn(st) with the files it opens recorded"""
    _OPENED.append(set())
    builtins.open = _rec_open
    io.open = _rec_open
    before = _snapshot()
    try:
        out = fn(st)
        _LASTOPS[:] = _diff(before)
    finally:
        files = _OPENED.pop()
        if not _OPENED:
            builtins.open = _real_open
            io.open = _real_io_open
        elif _OPENED:
            _OPENED[-1].update(files)
    return out, files


def _report():
    if STATS['hits'] or STATS['miss']:
        print('bmemo: builders kept {hits}, run {miss} (saved {saved}, new meshes {meshes_new}), not keepable {uncacheable}'
              .format(**STATS), file=sys.stderr, flush=True)


import atexit
atexit.register(_report)
