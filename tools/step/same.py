# -*- coding: utf-8 -*-
"""rev. 0.27: before a commit: STEP files that differ from the last commit only by their header (the date, the running count) go back to it, so that the
history keeps the changed bodies alone.   python3 -I tools/step/same.py"""
import os
import re
import subprocess

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def body(s):
    s = re.sub(rb'FILE_(NAME|DESCRIPTION)\(.*?\);', b'', s, flags=re.S)
    return re.sub(rb'Open\s+CASCADE\s+STEP\s+translator\s+8\.0\s+[\d.\s]+', b'', s)          # the count of the bodies written in the run


git = lambda *a: subprocess.check_output(['git', '-C', ROOT, *a])
names = [f for f in git('diff', '--name-only', '--no-renames', '--diff-filter=M', 'HEAD', '--', 'gen/step').decode().splitlines() if f.endswith('.step') and os.path.exists(os.path.join(ROOT, f))]
back = [f for f in names if body(open(os.path.join(ROOT, f), 'rb').read()) == body(git('show', 'HEAD:' + f))]
if back:
    git('checkout', 'HEAD', '--', *back)
print(f'STEP: {len(names)} changed, {len(back)} of them only by the date: put back')
