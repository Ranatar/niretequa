"""ТПМ-2, rev. 0.16b: the parts of the machine as the page shows them (gen/web/model.json + model.bin, written by
tools/model/webexport.py): world-space triangle meshes in the rest state, one per part, in the order of meta['parts']."""
import json, os
import numpy as np


def load(web_dir):
    meta = json.load(open(os.path.join(web_dir, 'model.json'), encoding='utf-8'))
    blob = open(os.path.join(web_dir, 'model.bin'), 'rb').read()
    Q, shapes = meta['Q'], []
    for off, nv, ni, i32 in meta['geoms']:
        q = np.frombuffer(blob, np.uint16, nv * 3, off).reshape(-1, 3).astype(np.float64)
        io = -(-(off + nv * 6) // 4) * 4
        idx = np.frombuffer(blob, np.uint32 if i32 else np.uint16, ni, io).astype(np.int64).reshape(-1, 3)
        shapes.append((q * Q, idx))
    parts = []
    for p in meta['parts']:
        v, f = shapes[p['geo']]
        parts.append((v + np.array(p['o']), f))
    return meta, parts
