"""rev. 0.18d: run a step of the chain only when what it really read has changed.

make reruns a step when a file it lists is newer; most steps then compute the same result (a changed wheel changes the
model, but not the nodes' dynamics). This runner watches what the step reads -- the files it opens, the modules it
imports (its own code), the folders it lists, the paths whose existence it asks about, in its worker processes too --
and what it writes. The next time, if every one of those inputs has the same content and the outputs are still what
it wrote, the step is not run: its outputs are touched (so make sees them up to date) and kept.

Not kept, always run: a step that starts another program (subprocess: what that one reads is not seen), a step that
fails, a step run with TPM_MEMO=0. Files of gen/rcache and gen/memo, and anything outside the repository (the Python
libraries), are neither inputs nor outputs. Environment variables TPM_* and PLAN_CACHE are part of the step's key.

rev. 0.18e: every step that runs leaves its run log in gen/runlog/<script>-<key>.txt (kept in the repository): how it
ended, how long it ran, and what it printed, without the progress lines ([label + seconds] ...). A step that is not run
keeps the log of its last run, so after a build `git diff gen/runlog` shows which steps ran and what changed in them.

Usage (the Makefile's PYM): python3 -I -u tools/memorun.py SCRIPT [ARGS...]"""
import os, sys, json, hashlib, builtins, io, time

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
MEMO = os.path.join(ROOT, 'gen', 'memo')
# the content caches (gen/rcache, gen/model_cache) hold values that are functions of their keys: what a step gives
# does not depend on what is in them, and many steps add to them -- not inputs, not outputs
SKIP_DIRS = (os.path.join(ROOT, 'gen', 'rcache') + os.sep, os.path.join(ROOT, 'gen', 'model_cache') + os.sep,
             MEMO + os.sep, os.path.join(ROOT, '.git') + os.sep)
ON = os.environ.get('TPM_MEMO', '1') != '0'
RUNLOG = os.path.join(ROOT, 'gen', 'runlog')
RUNLOG_MAX = 400                       # lines kept (the last ones)


class _Tee:
    """stdout as it is, and a copy of what is printed for the run log"""
    def __init__(self, out):
        self.out, self.buf = out, []

    def write(self, s):
        self.buf.append(s)
        return self.out.write(s)

    def flush(self):
        self.out.flush()

    def __getattr__(self, a):
        return getattr(self.out, a)


def _write_runlog(name, args, env, key, code, secs, text, _open):
    import re
    keep = [ln.rstrip() for ln in text.replace('\r', '\n').split('\n')
            if ln.strip() and not re.match(r'^\[[^\]]*\+\s*[0-9.]+ с\]', ln) and not ln.startswith('memo: ')]
    if len(keep) > RUNLOG_MAX:
        keep = [f'... ({len(keep) - RUNLOG_MAX} строк выше опущено)'] + keep[-RUNLOG_MAX:]
    m, s_ = divmod(int(round(secs)), 60)
    head = [f'# {name} {" ".join(args)}'.rstrip()] + ([f'# env: ' + ' '.join(f'{k}={v}' for k, v in env)] if env else []) + \
        [f'# exit {code}, ran {m} min {s_} s']
    os.makedirs(RUNLOG, exist_ok=True)
    fn = os.path.join(RUNLOG, name.replace(os.sep, '__').replace('/', '__')[:-3] + f'-{key[:6]}.txt')
    with _open(fn, 'w', encoding='utf-8') as f:
        f.write('\n'.join(head + keep) + '\n')


def _rel(p):
    try:
        a = os.path.abspath(os.fspath(p))
    except TypeError:
        return None
    if not a.startswith(ROOT + os.sep) or a.startswith(SKIP_DIRS) or a.endswith('.pyc') or '__pycache__' in a:
        return None
    return os.path.relpath(a, ROOT)


def md5_file(p):
    h = hashlib.md5()
    with open(os.path.join(ROOT, p), 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def state_of(kind, p):
    """the input's present content: a file's md5, a folder's listing, a path's existence"""
    a = os.path.join(ROOT, p)
    if kind == 'l':
        # the byte code Python leaves (__pycache__) is not part of a folder: a fresh clone has none
        return hashlib.md5('\n'.join(sorted(n for n in os.listdir(a) if n != '__pycache__' and not n.endswith('.pyc')))
                           .encode()).hexdigest() if os.path.isdir(a) else None
    if kind == 'e':
        return os.path.exists(a)
    return md5_file(p) if os.path.isfile(a) else None


TIMING = ('time', 'time_s')            # keys of an output that tell how long the step ran, not what it found


def _strip(v):
    if isinstance(v, dict):
        return {k: _strip(x) for k, x in v.items() if k not in TIMING}
    if isinstance(v, list):
        return [_strip(x) for x in v]
    return v


def _keep_if_only_timing(before, _open):
    """a JSON output that differs from what it was before the step only in its timing keys is put back as it was:
    otherwise its md5 changes on every run and every step that reads it runs again for nothing"""
    for a, old in before.items():
        try:
            with _open(a, 'rb') as f:
                new = f.read()
            if new != old and _strip(json.loads(new)) == _strip(json.loads(old)):
                with _open(a, 'wb') as f:
                    f.write(old)
        except (OSError, ValueError):
            pass


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    script = os.path.abspath(sys.argv[1])
    args = sys.argv[2:]
    env = sorted((k, v) for k, v in os.environ.items() if k.startswith('TPM_') or k == 'PLAN_CACHE')
    key = hashlib.md5(json.dumps([os.path.relpath(script, ROOT), args, env]).encode()).hexdigest()
    rec_path = os.path.join(MEMO, key + '.json')
    name = os.path.relpath(script, ROOT)
    if ON and os.path.exists(rec_path):
        try:
            rec = json.load(open(rec_path))
            same = all(state_of(k, p) == v for k, p, v in rec['inputs']) and \
                all(os.path.isfile(os.path.join(ROOT, p)) and md5_file(p) == v for p, v in rec['outputs'].items())
        except (ValueError, KeyError, OSError):
            same = False
        if same:
            now = time.time()
            for p in rec['outputs']:
                os.utime(os.path.join(ROOT, p), (now, now))
            print(f'memo: {name} -- what it reads has not changed: outputs kept ({len(rec["outputs"])})', flush=True)
            return 0
    os.makedirs(MEMO, exist_ok=True)
    t_start = time.time()
    tee = _Tee(sys.stdout)
    sys.stdout = tee
    log = os.path.join(MEMO, f'{key}.{os.getpid()}.log')
    fd = os.open(log, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_APPEND, 0o644)

    def ev(kind, p):
        r = _rel(p)
        if r is not None:
            try:
                os.write(fd, (kind + '\t' + r + '\n').encode())
            except OSError:
                pass

    _open = builtins.open
    before = {}                        # a JSON output as it was before the step wrote it (see _keep_if_only_timing)

    def stash(file):
        try:
            a = os.path.abspath(os.fspath(file))
        except TypeError:
            return
        if a.endswith('.json') and a not in before and _rel(a) is not None and os.path.isfile(a):
            with _open(a, 'rb') as f:
                before[a] = f.read()

    def hopen(file, mode='r', *a, **k):
        if isinstance(file, (str, bytes, os.PathLike)):
            w = any(c in mode for c in 'wax+')
            if w:
                stash(file)
            ev('w' if w else 'r', file)
        return _open(file, mode, *a, **k)
    builtins.open = hopen
    io.open = hopen
    _listdir, _scandir, _exists, _isfile, _isdir = os.listdir, os.scandir, os.path.exists, os.path.isfile, os.path.isdir

    def hlist(path='.'):
        ev('l', path); return _listdir(path)

    def hscan(path='.'):
        ev('l', path); return _scandir(path)

    def hexists(path):
        ev('e', path); return _exists(path)

    def hisfile(path):
        ev('e', path); return _isfile(path)

    def hisdir(path):
        ev('e', path); return _isdir(path)
    os.listdir, os.scandir, os.path.exists, os.path.isfile, os.path.isdir = hlist, hscan, hexists, hisfile, hisdir
    _replace, _rename = os.replace, os.rename

    def hreplace(src, dst, *a, **k):
        stash(dst); ev('w', dst); return _replace(src, dst, *a, **k)
    os.replace = hreplace

    def hrename(src, dst, *a, **k):
        ev('w', dst); return _rename(src, dst, *a, **k)
    os.rename = hrename
    import subprocess
    _popen_init = subprocess.Popen.__init__

    def hpopen(self, *a, **k):
        args = a[0] if a else k.get('args')
        # the one program started that reads nothing of the project: glfw (imported with mujoco) asks a Python of its
        # own for the version of its library
        harmless = isinstance(args, (list, tuple)) and len(args) == 3 and args[1] == '-c' and 'glfwGetVersion' in str(args[2])
        if not harmless:
            os.write(fd, b'x\t-\n')
        return _popen_init(self, *a, **k)
    subprocess.Popen.__init__ = hpopen

    import importlib.machinery
    busy = []

    class Finder:                          # the modules imported (in the worker processes too)
        @staticmethod
        def find_spec(fullname, path=None, target=None):
            if busy:
                return None
            busy.append(1)
            try:
                spec = importlib.machinery.PathFinder.find_spec(fullname, path)
                if spec is not None and spec.origin:
                    ev('m', spec.origin)
            finally:
                busy.pop()
            return None
    sys.meta_path.insert(0, Finder)
    me = os.path.abspath(__file__)
    for m in list(sys.modules.values()):
        f = getattr(m, '__file__', None)
        if f and os.path.abspath(f) != me:      # this file runs the step; what the step gives does not depend on it
            ev('m', f)
    ev('m', script)
    sys.argv = [script] + args
    import runpy
    code = 0
    try:
        runpy.run_path(script, run_name='__main__')
    except SystemExit as e:
        code = e.code if isinstance(e.code, int) else (0 if e.code is None else 1)
    import atexit
    try:
        atexit._run_exitfuncs()        # the script's own ends (caches saved): run here, while its writes are seen
    except Exception as e:
        print(f'memo: {name}: at exit: {e!r}', flush=True)
    sys.stdout.flush(); sys.stderr.flush()
    # the record: what was read, what was written (by any process of the step)
    builtins.open = io.open = _open
    os.listdir, os.scandir, os.path.exists, os.path.isfile, os.path.isdir = _listdir, _scandir, _exists, _isfile, _isdir
    os.replace, os.rename = _replace, _rename
    os.close(fd)
    _keep_if_only_timing(before, _open)
    reads, writes, impure = [], set(), False
    for line in _open(log, encoding='utf-8'):
        k, p = line.rstrip('\n').split('\t', 1)
        if k == 'x':
            impure = True
        elif k == 'w':
            writes.add(p)
        else:
            reads.append(('f' if k in 'rm' else k, p))
    os.remove(log)
    sys.stdout = tee.out
    try:
        _write_runlog(name, args, env, key, code, time.time() - t_start, ''.join(tee.buf), _open)
    except Exception as e:
        print(f'memo: {name}: run log not written: {e!r}', flush=True)
    if code != 0 or impure or not ON:
        if os.path.exists(rec_path):
            os.remove(rec_path)
        if impure and ON:
            print(f'memo: {name} starts other programs: not kept', flush=True)
        return code
    # files read by C code (FreeType through Pillow or freetype-py): all the fonts, when such a reader was loaded
    if any(m in sys.modules for m in ('PIL.ImageFont', 'freetype')):
        for dp, dn, fn in os.walk(os.path.join(ROOT, 'fonts')):
            for f in fn:
                reads.append(('f', os.path.relpath(os.path.join(dp, f), ROOT)))
    inputs, seen = [], set()
    for k, p in reads:
        if (k, p) in seen or (k == 'f' and p in writes):
            continue
        seen.add((k, p))
        inputs.append([k, p, state_of(k, p)])
    outputs = {p: md5_file(p) for p in sorted(writes) if os.path.isfile(os.path.join(ROOT, p))}
    tmp = rec_path + '.tmp'
    with _open(tmp, 'w') as f:
        json.dump(dict(script=name, args=args, inputs=inputs, outputs=outputs, time=time.time()), f, indent=0)
    os.replace(tmp, rec_path)
    print(f'memo: {name} -- inputs {len(inputs)}, outputs {len(outputs)} kept for the next run', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
