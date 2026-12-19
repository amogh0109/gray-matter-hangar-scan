"""Independent coverage map for completed fixed-station scans. Never used in sensing."""
import json
import argparse
import shutil
from pathlib import Path
import numpy as np
import igl
from scipy.spatial import cKDTree
from evaluate import PUBLIC, point_errors
from experiment_log import fixed_record

SRC = Path(__file__).resolve().parent / '.staging/fixed'
DEST = PUBLIC/'fixed'
N = 1_000_000

def measure(src, s, vertices, faces, surface):
    # Rays are ordered by angle. Restrict each query to samples within the
    # block's expanded bounds, and combine the closest distances across blocks.
    assert src.stat().st_size==s['points']*12
    nearest = np.full(len(surface),np.inf)
    accepted, sum_sq, examples = 0, 0., []
    with src.open('rb') as f:
        while True:
            xyz = np.fromfile(f,'<f4',count=3*800_000).reshape(-1,3).astype(float)
            if not len(xyz): break
            assert np.isfinite(xyz).all()
            keep, stats = point_errors(xyz,vertices,faces)
            xyz = xyz[keep]
            if not len(xyz): continue
            accepted += len(xyz)
            sum_sq += len(xyz)*stats['rms_point_to_mesh_mm']**2
            examples.extend(xyz[np.linspace(0,len(xyz)-1,34,dtype=int)])
            candidates = np.flatnonzero(np.all((surface>=xyz.min(0)-.101)&(surface<=xyz.max(0)+.101),axis=1))
            d = cKDTree(xyz).query(surface[candidates],distance_upper_bound=np.nextafter(.1,1.),workers=4)[0]
            nearest[candidates] = np.minimum(nearest[candidates],d)
    s.update(accepted=accepted,rms=float(np.sqrt(sum_sq/accepted)),
             lines=np.asarray(examples)[np.linspace(0,len(examples)-1,34,dtype=int)].round(4).tolist(),
             hits3=int(np.count_nonzero(nearest<=.003)),hits100=int(np.count_nonzero(nearest<=.1)))
    return nearest

def reference_samples(mesh=PUBLIC/'models/b787_10.stl'):
    vertices, faces = igl.read_triangle_mesh(str(mesh))
    cumulative = np.cumsum(igl.doublearea(vertices,faces)*.5)
    # Same uniform surface sample sequence as evaluate.py, seed 42.
    pick,u,v = np.random.default_rng(42).random((N,3)).T
    a,b,c = vertices[faces[np.searchsorted(cumulative,pick*cumulative[-1],side='right')]].transpose(1,0,2)
    flip = u+v>1
    u[flip],v[flip] = 1-u[flip],1-v[flip]
    surface = a + u[:,None]*(b-a) + v[:,None]*(c-a)
    return vertices,faces,surface,float(cumulative[-1])

def main(refined=False,raised=False):
    original = SRC.parent/'refined' if refined else SRC
    source = SRC.parent/'raised' if raised else original
    if raised and refined:
        source = source/'refined'
    dest = DEST/'raised' if raised else DEST
    if refined:
        dest = dest/'refined'
    data = json.loads((source/'stations.json').read_text())
    vertices,faces,surface,area = reference_samples()
    data.update(area=area,samples=N)
    dest.mkdir(exist_ok=True, parents=True)
    masks = np.zeros((2,N),np.uint8)
    if raised:
        # Survey and rays for S01–S04 are unchanged. Keep their station masks.
        baseline = DEST/'refined' if refined else DEST
        prev = json.loads((baseline/'results.json').read_text())
        with (baseline/'map.bin').open('rb') as f:
            saved = np.fromfile(f,'<f4',count=3*N).reshape(N,3)
            assert np.array_equal(saved,surface.astype('<f4'))
            masks[:] = np.fromfile(f,'u1').reshape(2,N) & 15
        for i in range(4):
            orig = prev['stations'][i]
            assert all(orig[k]==v for k,v in data['stations'][i].items())
            data['stations'][i] = orig
    total = sum(s['points'] for s in data['stations'])
    assert len(data['stations'])==8
    with (dest/'scan.ply').open('wb') as out:
        out.write(('ply\nformat binary_little_endian 1.0\ncomment metres Z up\n'
                   f'element vertex {total}\nproperty float x\nproperty float y\nproperty float z\nend_header\n').encode())
        for s in sorted(data['stations'],key=lambda r:r['id']!=3):
            i=s['id']-1
            reuse = raised and i<4
            src = (original if reuse else source)/f"{s['id']}.bin"
            assert src.stat().st_size==s['points']*12
            with src.open('rb') as f:
                shutil.copyfileobj(f,out)
            if reuse: continue
            nearest = measure(src,s,vertices,faces,surface)
            masks[0,nearest<=.003] |= 1<<i
            masks[1,nearest<=.1] |= 1<<i
            print(s['id'],s['accepted'],s['rms'],s['hits3'],s['hits100'],flush=True)
    assert not np.any(masks[0] & ~masks[1])
    data.update(hits3=int(np.count_nonzero(masks[0])),hits100=int(np.count_nonzero(masks[1])))
    print(total,data['hits3'],data['hits100'])
    with (dest/'map.bin').open('wb') as out:
        surface.astype('<f4').tofile(out)
        masks.tofile(out)
    (dest/'results.json').write_text(json.dumps(data,allow_nan=False))
    fixed_record(dest,data)

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--refined',action='store_true')
    parser.add_argument('--raised',action='store_true')
    main(**vars(parser.parse_args()))
