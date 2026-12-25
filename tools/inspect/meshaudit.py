"""rev. 0.18f: the faults of the meshes in the files of the build (geo.faults: micro edges, needles, edges of more than two
triangles, a surface that touches itself): the assembly's GLB and every STL. The build checks its own output the same
way (build.py); this reads the files themselves.
Usage: python3 -I tools/inspect/meshaudit.py [FILE.glb | FILE.stl | DIR ...]   (default: gen/model; exits 1 on a fault)"""
import os, sys, glob
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
import trimesh, geo  # noqa: E402

args = sys.argv[1:] or [paths.MODEL]
files = []
for a in args:
    files += sorted(glob.glob(os.path.join(a, '**', '*.stl'), recursive=True) + glob.glob(os.path.join(a, '*.glb'))) if os.path.isdir(a) else [a]
bad = n = 0
for f in files:
    if f.endswith('.glb'):
        sc = trimesh.load(f, process=False)
        items = []
        for node in sc.graph.nodes_geometry:
            T, g = sc.graph[node]
            m = sc.geometry[g].copy(); m.apply_transform(T)
            items.append((node, np.asarray(m.vertices) * 1000, np.asarray(m.faces)))
    else:
        T = np.asarray(trimesh.load(f, process=False).triangles, float)
        V, i = np.unique(T.reshape(-1, 3), axis=0, return_inverse=True)      # an STL has no shared vertices: joined exactly
        items = [(os.path.relpath(f, paths.ROOT), V, i.reshape(-1, 3))]
    for name, V, F in items:
        n += 1
        r = geo.faults(V, F)
        if r:
            bad += 1
            print(f'  {name}: {r}')
print(f'meshes {n}, with faults {bad}')
sys.exit(1 if bad else 0)
