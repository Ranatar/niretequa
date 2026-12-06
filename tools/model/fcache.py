"""rev. 0.16a: caches of the build kept in the repository, one file per kind (and per font for the font's kinds).

Each file holds a fingerprint and a map: key -> value. The fingerprint is the md5 of the sources that make the values
and of the font and data they read; a file whose fingerprint differs from the current one is ignored (its values are
made anew and the file rewritten), so a changed code or font never gets a stale value. Library versions are not part
of the fingerprint: a value made with another version of shapely or manifold3d is still what the code makes.

Before 0.16a the caches were one small file per glyph (hundreds per font, gitignored, keyed by the glyph's name only).
The files are written at the end of the run when something was added; prune(kind) at the end of a full build drops the
values it did not ask for (the part numbers: a part that changed leaves its old value behind)."""
import os, pickle, hashlib, atexit

_stores = {}
ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
_MISS = object()


def fingerprint(paths, extra=''):
    h = hashlib.md5()
    for p in paths:
        h.update(os.path.basename(p).encode())        # rev. 0.16b: the name, not the place (moving a file keeps the cache)
        with open(p, 'rb') as f:
            h.update(f.read())
    h.update(extra.encode())
    return h.hexdigest()


class Store:
    def __init__(self, path, fp):
        self.path, self.fp = path, fp
        self.map, self.used, self.dirty, self.pruned = {}, set(), False, False
        try:
            with open(path, 'rb') as f:
                old = pickle.load(f)
            if old.get('fp') == fp:
                self.map = old['map']
        except (OSError, EOFError, pickle.UnpicklingError, KeyError, AttributeError, TypeError):
            pass

    def get(self, key, default=None):
        v = self.map.get(key, _MISS)
        if v is _MISS:
            return default
        self.used.add(key)
        return v

    def __contains__(self, key):
        return key in self.map

    def put(self, key, value):
        self.map[key] = value
        self.used.add(key)
        self.dirty = True

    def prune(self):
        """Keep only the values asked in this run (call at the end of a run that asks for all of them)."""
        if set(self.map) != self.used:
            self.map = {k: v for k, v in self.map.items() if k in self.used}
            self.dirty = True

    def save(self):
        if not self.dirty:
            return
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        tmp = self.path + '.tmp'
        with open(tmp, 'wb') as f:
            pickle.dump({'fp': self.fp, 'map': dict(sorted(self.map.items()))}, f, protocol=4)
        os.replace(tmp, self.path)
        self.dirty = False


def store(path, fp):
    s = _stores.get(path)
    if s is None or s.fp != fp:
        s = _stores[path] = Store(path, fp)
    return s


@atexit.register
def save_all():
    for s in _stores.values():
        s.save()
