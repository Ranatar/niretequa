"""rev. 0.18d: results kept by what they are computed from (content-addressed): a check of two parts is the same as long
as the two meshes are the same, whatever else changed in the model. A part's key is the md5 of its mesh as built
(vertices and triangles), so whatever made the mesh change -- its own code, a hole cut for a screw, a bore, a part it is
shaped against -- changes the key: nothing has to know what depends on what.

Stores are files gen/rcache/<kind>.pkl (not in the repository): a map key -> value, kept with the fingerprint of the
code that makes the values (the caller passes the files whose code it is) and of the geometry library's version; a store
whose fingerprint differs is dropped whole. A store is written at the end of the run (atexit) when anything was added;
values not asked for in a run are kept (another state, another part may ask for them again), and a store larger than
LIMIT entries drops the oldest half.

TPM_RCACHE=0 in the environment turns every store off (a cold run: everything computed anew, nothing written) -- the
control run that must give the same results.

What uses it: the pair volumes of the model's checks (checks.py, scenarios.py, contacts.py), the poses of the physics
snapshot (physics/snapshot.py), the removal paths and the supports of the assembly (assembly/facts.py, seats.py)."""
import os, sys, pickle, hashlib, atexit, time

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
DIR = os.path.join(ROOT, 'gen', 'rcache')
ON = os.environ.get('TPM_RCACHE', '1') != '0'
LIMIT = 3_000_000
_stores = {}


def _libver():
    try:
        from importlib.metadata import version
        return version('manifold3d')
    except Exception:
        return ''


def fingerprint(files, extra=''):
    h = hashlib.md5()
    for f in files:
        h.update(os.path.basename(f).encode())
        with open(f, 'rb') as fh:
            h.update(fh.read())
    h.update(extra.encode())
    h.update(_libver().encode())
    h.update(sys.version.split()[0].encode())
    return h.hexdigest()


class Store:
    def __init__(self, kind, files, extra=''):
        self.kind = kind
        self.path = os.path.join(DIR, kind + '.pkl')
        self.fp = fingerprint(files, extra)
        self.map, self.dirty = {}, False
        self.hits = self.miss = 0
        if not ON:
            return
        try:
            with open(self.path, 'rb') as f:
                old = pickle.load(f)
            if old.get('fp') == self.fp:
                self.map = old['map']
        except (OSError, EOFError, pickle.UnpicklingError, KeyError, AttributeError, TypeError, ValueError):
            pass

    def get(self, key, make):
        """the value for key, made by make() if the store has none"""
        if ON:
            v = self.map.get(key, _MISS)
            if v is not _MISS:
                self.hits += 1
                return v
        self.miss += 1
        v = make()
        if ON:
            self.map[key] = v
            self.dirty = True
        return v

    def save(self):
        if not (ON and self.dirty):
            return
        if len(self.map) > LIMIT:
            keep = list(self.map.items())[len(self.map) // 2:]
            self.map = dict(keep)
        os.makedirs(DIR, exist_ok=True)
        tmp = f'{self.path}.{os.getpid()}.tmp'
        with open(tmp, 'wb') as f:
            pickle.dump(dict(fp=self.fp, map=self.map, saved=time.time()), f, protocol=pickle.HIGHEST_PROTOCOL)
        os.replace(tmp, self.path)
        self.dirty = False

    def merge(self, items):
        """values made elsewhere (in worker processes): added to the store"""
        if ON and items:
            self.map.update(items)
            self.dirty = True


_MISS = object()


def store(kind, files, extra=''):
    """the store of this kind (one per process); files: the code that makes its values"""
    s = _stores.get(kind)
    if s is None:
        s = _stores[kind] = Store(kind, files, extra)
    return s


@atexit.register
def _save_all():
    for s in _stores.values():
        try:
            s.save()
        except OSError:
            pass


def report():
    return {k: dict(hits=s.hits, miss=s.miss, size=len(s.map)) for k, s in _stores.items()}


# ------------------------------------------------------------------ meshes' keys
from collections import OrderedDict


EPOCH = [0]          # parts.build() counts its calls: a mesh seen in two builds is a part that did not move


class IdMemo:
    """values kept by a mesh object's id (the object is held, so the id is not reused meanwhile). A mesh seen in one
    build only stays on a short list; one seen again in a later build (a part that does not move: the same object in
    every state) is kept among the last 2500 such. Without the two tiers the meshes of the moving parts of every state stayed in
    memory (8 GB)."""
    def __init__(self, probation=1200, keep=2500):
        self.new, self.old, self.P, self.K = OrderedDict(), OrderedDict(), probation, keep

    def get(self, m, make):
        i = id(m)
        e = self.old.get(i)
        if e is not None and e[0] is m:
            self.old.move_to_end(i)
            return e[1]
        e = self.new.get(i)
        if e is not None and e[0] is m:
            if e[2] != EPOCH[0]:
                del self.new[i]
                self.old[i] = e
                while len(self.old) > self.K:
                    self.old.popitem(last=False)
            return e[1]
        v = make(m)
        self.new[i] = (m, v, EPOCH[0])
        while len(self.new) > self.P:
            self.new.popitem(last=False)
        return v


    def seed(self, m, v):
        """a value known beforehand (a mesh read back from a store, with its key)"""
        self.new[id(m)] = (m, v, EPOCH[0])
        while len(self.new) > self.P:
            self.new.popitem(last=False)


def _mesh_key(m):
    import numpy as np
    mm = m.to_mesh()
    V = np.round(np.asarray(mm.vert_properties, dtype=np.float64)[:, :3], 6)
    F = np.asarray(mm.tri_verts, dtype=np.int64)
    h = hashlib.md5(V.tobytes())
    h.update(F.tobytes())
    return h.hexdigest()


_MK = IdMemo()


def mesh_key(m):
    """md5 of a Manifold's vertices (rounded to 1e-6 mm) and triangles"""
    return _MK.get(m, _mesh_key)


def seed_key(m, k):
    _MK.seed(m, k)


def array_key(*arrays):
    import numpy as np
    h = hashlib.md5()
    for a in arrays:
        a = np.ascontiguousarray(a)
        h.update(str(a.dtype).encode()); h.update(str(a.shape).encode()); h.update(a.tobytes())
    return h.hexdigest()


# ------------------------------------------------------------------ the pair volume of the model's checks
_VOL = None


def pair_volume(a, b):
    """volume of the intersection of two Manifolds, kept by the two meshes' keys (the order does not matter)"""
    global _VOL
    if _VOL is None:
        _VOL = store('pairvol', [], 'manifold intersection volume, v1')
    ka, kb = mesh_key(a), mesh_key(b)
    key = (ka, kb) if ka <= kb else (kb, ka)
    return _VOL.get(key, lambda: (a ^ b).volume())
