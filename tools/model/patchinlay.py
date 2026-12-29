"""rev. 0.24: a changed ornament put into what the model has written, without building the model anew (an hour): for a silver inlay of
the case only. It touches nothing that moves and carries nothing, so the order of assembly and the physics stay as they were; what
could still go wrong -- the new silver in another part, a panel in pieces, a fault in a mesh -- is checked here.

Usage: python3 -I tools/model/patchinlay.py "case bay back"          the panel; its inlay is "<panel> inlay"
Then: the page and the assembly's data (webexport.py, build_page.py, webdata.py), the pictures, the STEP (printed.py with --only).
Rewritten: gen/model/stl/<panel>, printable.json, tpm2_assembly.glb. The next full build makes the same from the sources."""
import json
import os
import struct
import sys

import numpy as np

sys.path[:0] = [os.path.dirname(os.path.abspath(__file__)), os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')]
import trimesh                               # noqa: E402

import bores                                 # noqa: E402
import checks                                # noqa: E402
import geo                                   # noqa: E402
import partnum                               # noqa: E402
import parts as PT                           # noqa: E402
import paths                                 # noqa: E402

OUT = os.path.join(paths.ROOT, 'gen', 'model')


def mesh(name, m, scale=1.0):
    """as build.py: cleaned, checked"""
    V, F = geo.to_arrays(geo.clean(m)); bad = geo.faults((V * scale).astype(np.float32).astype(float) / scale, F)
    assert not bad, (name, bad)
    return V, F


def put_glb(path, new):
    """the meshes of the named nodes changed in the file, all the rest byte for byte"""
    g = open(path, 'rb').read(); n = struct.unpack('<I', g[12:16])[0]; J = json.loads(g[20:20 + n]); B = g[28 + n:]
    put = {}
    for node in J['nodes']:
        if node['name'] in new:
            V, F = new[node['name']]; V = (V / 1000.0).astype('<f4'); pr = J['meshes'][node['mesh']]['primitives'][0]
            ia, ip = J['accessors'][pr['indices']], J['accessors'][pr['attributes']['POSITION']]
            assert set(pr['attributes']) == {'POSITION'} and ia['componentType'] == 5125
            ia.update(count=int(F.size), max=[int(F.max())], min=[int(F.min())]); ip.update(count=len(V), max=V.max(0).astype(float).tolist(), min=V.min(0).astype(float).tolist())
            put[ia['bufferView']] = F.astype('<u4').tobytes(); put[ip['bufferView']] = V.tobytes()
    assert len(put) == 2 * len(new)
    out = []; at = 0
    for k, v in enumerate(J['bufferViews']):
        b = put.get(k, B[v.get('byteOffset', 0):v.get('byteOffset', 0) + v['byteLength']]); v['byteOffset'] = at; v['byteLength'] = len(b)
        b += bytes(-len(b) % 4); out.append(b); at += len(b)
    b = b''.join(out); J['buffers'][0]['byteLength'] = len(b); t = json.dumps(J, separators=(',', ':')).encode(); t += b' ' * (-len(t) % 4)
    open(path, 'wb').write(struct.pack('<4sII', b'glTF', 2, 28 + len(t) + len(b)) + struct.pack('<I4s', len(t), b'JSON') + t + struct.pack('<I4s', len(b), b'BIN\0') + b)


def main(host):
    inl = host + ' inlay'; ps = PT.build(PT.State()); by = {p.name: p for p in ps}
    assert by[host].group == 'case' and by[host].printable.inlays == [inl], 'only a panel of the case with one inlay'
    # the silver touches nothing but its own panel
    bb = checks.bboxes(ps); i = [p.name for p in ps].index(inl)
    for j in ((bb[:, :3] < bb[i, 3:]).all(1) & (bb[:, 3:] > bb[i, :3]).all(1)).nonzero()[0]:
        q = ps[j]
        if q.name in (host, inl) or q.kind == 'ref':
            continue
        v = (by[inl].mesh ^ q.mesh).volume(); assert v < 0.05, f'{inl} / {q.name}: {v:.2f} mm3'
    cuts = json.load(open(os.path.join(OUT, 'bores.json')))['cuts']; marks = json.load(open(os.path.join(OUT, 'numbers.json')))
    assert inl not in marks and not any(inl in (c['host'], c['guest']) for c in cuts), 'the inlay has holes or a number: a full build'
    rows = json.load(open(os.path.join(OUT, 'printable.json'))); row, = [r for r in rows if r['names'] == [host]]
    # the printed panel: its holes, its number, the silver, the face up
    body = bores.apply(ps, cuts, 'stl')[0].get(host, by[host].mesh); f = by[host].printable; whole = f.rebuild(body, [by[inl].mesh])
    m = f.rebuild(partnum.cut(body, marks[host]), [by[inl].mesh]); rot, dims, fits = checks.bed_fit(whole, keep_up=True)
    m = m.rotate((rot[0], rot[1], 0)).rotate((0, 0, rot[2])); b = m.bounding_box(); m = m.translate((-b[0], -b[1], -b[2]))
    own = [c for c in m.decompose() if c.volume() > bores.SLIVER]; assert len(own) == 1 and fits, len(own)
    V, F = mesh(host, own[0]); trimesh.Trimesh(V, F, process=False).export(os.path.join(OUT, 'stl', row['file']))
    dens = 1.27e-3                                      # PETG, as in build.py
    row.update(dims=[round(float(d), 1) for d in dims], vol=round(float(whole.volume()), 0), mass=round(float(whole.volume()) * dens, 1))
    json.dump(rows, open(os.path.join(OUT, 'printable.json'), 'w'), ensure_ascii=False, indent=1)
    put_glb(os.path.join(OUT, 'tpm2_assembly.glb'), {inl: mesh(inl, by[inl].mesh, 1e-3)})
    print(f"{host}: {row['file']}, {row['dims']} mm, {row['mass']} g; the inlay {by[inl].mesh.volume():.0f} mm3 in {len(by[inl].mesh.decompose())} pieces")


if __name__ == '__main__':
    main(sys.argv[1])
