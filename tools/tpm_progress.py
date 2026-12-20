"""Line-based progress for interactive runs and redirected build logs."""

from functools import partial
from time import monotonic


class Console:
    def __init__(self, label):
        self.label = label
        self.started = self.last_update = monotonic()

    def note(self, message):
        self.last_update = monotonic()
        elapsed = self.last_update - self.started
        print(f'[{self.label} +{elapsed:7.1f} с] {message}', flush=True)

    def count(self, label, done, total, detail='', *, every=None):
        if done == total or (every and done % every == 0) or monotonic() - self.last_update >= 10:
            suffix = f' · {detail}' if detail else ''
            self.note(f'{label} {done}/{total}{suffix}')

    def track(self, label, items, *, describe=str, every=None):
        total = len(items)
        self.note(f'{label} · всего {total}')
        for done, item in enumerate(items, 1):
            yield item
            self.count(label, done, total, describe(item), every=every)


def _indexed_call(fn, task):
    index, item = task
    return index, fn(item)


def collect(pool, fn, items, console, label, *, chunksize=1, describe=str):
    """Report jobs as they finish while returning results in input order."""
    result = [None] * len(items)
    jobs = pool.imap_unordered(partial(_indexed_call, fn), enumerate(items), chunksize)
    for done, (index, value) in enumerate(jobs, 1):
        result[index] = value
        console.count(label, done, len(items), describe(items[index]))
    return result
