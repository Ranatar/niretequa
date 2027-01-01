"""rev. 0.27: the memory of a long run over the machine's states. Meshes are held in several places (parts._MEMO, bmemo._MESHES, the
rcache.IdMemo lists by mesh, the libc arenas); over some thousand states they grew to 6-8 GB and the build was killed. trim() lets
them go -- they come back from the stores on disk when asked for -- and writes the stores of rcache, so a run stopped later keeps them."""
import ctypes, gc, os


def rss():
    """MB this process holds"""
    with open('/proc/self/statm') as f:
        return int(f.read().split()[1]) * os.sysconf('SC_PAGE_SIZE') // 2 ** 20


def trim(limit=0):
    """limit: only when the process holds more MB than that"""
    try:
        if limit and rss() < limit:
            return False
    except OSError:                        # no /proc
        return False
    import parts as PT, rcache as RC, bmemo as BM
    PT._MEMO.clear(); BM._MESHES.clear()
    for o in gc.get_objects():
        if isinstance(o, RC.IdMemo):
            o.new.clear(); o.old.clear()
    gc.collect()
    try:
        ctypes.CDLL('libc.so.6').malloc_trim(0)
    except OSError:
        pass
    RC._save_all()
    return True
