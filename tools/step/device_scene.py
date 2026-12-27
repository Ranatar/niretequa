# -*- coding: utf-8 -*-
"""rev. 0.22a: the parts of the coat of arms out of its Blender scene (the author's mire-nolmeo-scripts: mire-nolmeo.blend, build.py).

    python3 tools/step/device_scene.py DIR_OF_SCRIPTS      (needs bpy; run once: the result is kept in data/device)

The relief's STL is the same scene in bare triangles. Here each of its 47 parts keeps its name and its own sides, so device_exact.py can tell
a stone from a wire. Out: data/device/mire_nolmeo_v12_parts.npz (mm; the wires as the centres of their rings and one radius)."""
import importlib.util
import json
import os
import sys

import bpy
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); RING = 10
sys.dont_write_bytecode = True


def main(d):
    bpy.ops.wm.open_mainfile(filepath=os.path.join(d, 'mire-nolmeo.blend'), use_scripts=False)
    sys.path.insert(0, d); sp = importlib.util.spec_from_file_location('mn_build', os.path.join(d, 'build.py')); B = importlib.util.module_from_spec(sp); sp.loader.exec_module(B)
    mm = 1000 * bpy.context.scene.unit_settings.scale_length; objs = [o for o in bpy.data.collections['Mírë Nolmeo'].objects if o.type == 'MESH']
    for o in objs:
        if 'three-color cut' in o.name:
            B.shape_trillion(o, 0.064 / mm)
    bpy.context.view_layer.update(); names, out = [], {}
    for i, o in enumerate(objs):
        M = np.array(o.matrix_world); V = (np.array([v.co[:] for v in o.data.vertices]) @ M[:3, :3].T + M[:3, 3]) * mm; names.append(o.name)
        if 'braid' in o.name:
            R = V.reshape(-1, RING, 3); C = R.mean(1); out[f'c{i}'] = np.round(C, 6); out[f'r{i}'] = np.linalg.norm(R - C[:, None], axis=2).mean()
        else:
            o.data.calc_loop_triangles(); out[f'v{i}'] = np.round(V, 6); out[f't{i}'] = np.array([t.vertices[:] for t in o.data.loop_triangles], np.int32)
    np.savez_compressed(os.path.join(HERE, '..', '..', 'data', 'device', 'mire_nolmeo_v12_parts.npz'), names=json.dumps(names, ensure_ascii=False), **out)
    print(len(names), 'parts')


if __name__ == '__main__':
    main(os.path.abspath(sys.argv[1]))
