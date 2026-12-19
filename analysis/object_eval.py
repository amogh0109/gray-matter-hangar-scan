"""Offline validation, geometric obstruction checks and whole-object scoring."""
import json
import sys
import numpy as np
import igl
from fixed_eval import PUBLIC, SRC, N, reference_samples, measure
from experiment_log import capture

DEST = PUBLIC/'challenges'
BASE = PUBLIC/'fixed/raised/refined/roof/results.json'

def verify(mesh,witness,stations):
    vertices,faces = igl.read_triangle_mesh(str(mesh))
    vertices,idx = np.unique(vertices,axis=0,return_inverse=True)
    faces = idx.ravel()[faces]
    assert igl.is_vertex_manifold(faces).all() and igl.is_edge_manifold(faces)[0]
    assert not len(igl.boundary_facets(faces)[0])
    assert len(np.unique(igl.facet_components(faces)[-1]))==1
    edges = np.concatenate([faces[:,[k,(k+1)%3]] for k in range(3)])
    assert set(map(tuple,edges)) == set(map(tuple,edges[:,::-1]))
    a,b,c = vertices[faces].transpose(1,0,2)
    assert (np.cross(a,b)*c).sum()>0 and igl.doublearea(vertices,faces).min()>0
    assert vertices[:,2].min()>=0
    # Project to the actual exported float32 surface.
    d2,_,point = igl.point_mesh_squared_distance(np.array([witness]),vertices,faces)
    assert d2[0]<1.e-10
    point = point[0]
    checks = []
    for s in stations:
        origin = np.asarray(s['xyz'])
        t = np.arange(1,4096)/4096.
        p = point + t[:,None]*(origin-point)
        signed = igl.signed_distance(p,vertices,faces)[0]
        j = signed.argmin()
        # Confirm the selected obstruction independently by winding number.
        assert igl.winding_number(vertices,faces,p[j:j+1])[0]>.99
        clearance = float(igl.point_mesh_squared_distance(p[j:j+1],vertices,faces)[0][0]**.5)
        # A 20 mm displacement of the witness plus a 3 mm hit tolerance
        # displaces the interior point on the segment by at most 23 mm.
        assert clearance>.023, (s['id'],clearance)
        checks.append(dict(id=s['id'],fraction_from_witness=t[j],interior_clearance_m=clearance))
    return dict(witness=point.tolist(),patch_radius_m=.020,tolerance_m=.003,checks=checks)

def main(name,verify_only=False):
    folder = DEST/name
    source = SRC.parent/'challenges'/name
    mesh = folder/f'{name}.stl'
    baseline = json.loads(BASE.read_text())['stations']
    proof = verify(mesh,json.loads((folder/'witness.json').read_text()),baseline)
    print(name,'blocked for all stations',flush=True)
    if verify_only: return
    data = json.loads((source/'stations.json').read_text())
    # Older recordings also contain S10. Ignore it even when reusing raw files.
    data['stations']=[s for s in data['stations'] if s['id']<=9]
    assert len(data['stations'])==len(baseline)==9
    for s,b in zip(data['stations'],baseline):
        assert (s['id'],s['xyz'],s['inverted'])==(b['id'],b['xyz'],b.get('inverted',False))
    vertices,faces,surface,area = reference_samples(mesh)
    masks = np.zeros((2,N),'<u2')
    for s in data['stations']:
        i = s['id']
        nearest = measure(source/f'{i}.bin',s,vertices,faces,surface)
        masks[0,nearest<=.003] |= 1<<(i-1)
        masks[1,nearest<=.1] |= 1<<(i-1)
        print(name,i,flush=True)
    assert not np.any(masks[0] & ~masks[1])
    data.update(samples=N,area=area,proof=proof,hits3=int(np.count_nonzero(masks[0])),
                hits100=int(np.count_nonzero(masks[1])))
    with (folder/'map.bin').open('wb') as f:
        surface.astype('<f4').tofile(f)
        masks.tofile(f)
    (folder/'results.json').write_text(json.dumps(data,allow_nan=False))
    print(capture(f'Nine fixed scanners · {name} · targeted full resolution',data,
                  dict(dataset=folder.relative_to(PUBLIC.parent).as_posix(),surface_seed=42)))
    print(name,data['hits3'],data['hits100'],flush=True)

if __name__=='__main__':
    for name in [x for x in sys.argv[1:] if x!='--verify'] or ['spool','die','manifold']:
        main(name,'--verify' in sys.argv)
