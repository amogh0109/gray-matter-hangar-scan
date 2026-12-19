"""Evaluate floor-center S10 once against the same samples, then combine with S01–09."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
import numpy as np
from scipy.spatial import cKDTree
import igl
from fixed_eval import SRC, DEST, N, reference_samples
from experiment_log import fixed_record

CHUNK = 400_000

def setup(src):
    global path,vertices,faces,surface,tree
    path = src
    vertices,faces,surface,_ = reference_samples()
    tree = igl.AABB()
    tree.init(vertices,faces)

def measure_chunk(i):
    with path.open('rb') as f:
        f.seek(i*CHUNK*12)
        xyz = np.fromfile(f,'<f4',count=CHUNK*3).reshape(-1,3).astype(float)
    assert np.isfinite(xyz).all()
    squared = tree.squared_distance(vertices,faces,xyz)[0]
    assert np.all(np.isfinite(squared)) and np.all(squared>=0)
    keep = squared <= .1**2
    xyz = xyz[keep]
    if not len(xyz):
        return 0,0,[],[],[]
    lo = xyz.min(0)-.101
    hi = xyz.max(0)+.101
    nearby = np.ones(N,bool)
    for j in range(3):
        nearby &= (surface[:,j]>=lo[j]) & (surface[:,j]<=hi[j])
    candidates = np.flatnonzero(nearby)
    # The same surface sample may be reached by returns in multiple chunks.
    # Test every candidate and union hits. No point thinning or interpolation.
    d = cKDTree(xyz).query(surface[candidates],distance_upper_bound=np.nextafter(.1,1.))[0]
    return (len(xyz),float(squared[keep].sum()),xyz[len(xyz)//2].round(4).tolist(),
            candidates[d<=.003],candidates[d<=.1])

def measure(src,station,workers):
    assert src.stat().st_size==station['points']*12
    chunks=math.ceil(station['points']/CHUNK)
    accepted=0
    error=0.
    lines=[]
    masks=np.zeros((2,N),dtype='<u2')
    with ProcessPoolExecutor(max_workers=workers,initializer=setup,initargs=(src,)) as pool:
        for i,(count,squared,line,fine,wide) in enumerate(pool.map(measure_chunk,range(chunks))):
            if count:
                accepted+=count
                error+=squared
                lines.append(line)
                masks[0,fine]=512
                masks[1,wide]=512
            if (i+1)%100==0:
                print(f'{i+1} of {chunks} blocks',flush=True)
    station.update(accepted=accepted,rms=1000*math.sqrt(error/accepted),
                   lines=[lines[i] for i in np.linspace(0,len(lines)-1,34,dtype=int)],
                   hits3=int(np.count_nonzero(masks[0])),hits100=int(np.count_nonzero(masks[1])))
    return masks

def run(refined,workers):
    res='refined' if refined else ''
    source=SRC.parent/'bottom'/res
    meta=json.loads((source/'station.json').read_text())
    s=meta['station']
    assert s['id']==10 and s['xyz']==[0,0,1.178]
    _,_,surface,area=reference_samples()
    extra=measure(source/'10.bin',s,workers)
    for placement in ('raised',''):
        base=DEST/placement/res/'roof'
        out=base/'bottom'
        out.mkdir(exist_ok=True)
        data=json.loads((base/'results.json').read_text())
        assert all(data[k]==meta[k] for k in ['cols','rows','seed'])
        assert data['samples']==N and data['area']==area and len(data['stations'])==9
        with (base/'map.bin').open('rb') as f:
            saved=np.fromfile(f,'<f4',count=3*N).reshape(N,3)
            assert np.array_equal(saved,surface.astype('<f4'))
            old=np.fromfile(f,'<u2').reshape(2,N)
        assert old.max()<=511
        masks=old|extra
        assert not np.any(masks[0]&~masks[1])
        assert data['hits3']==np.count_nonzero(masks[0]&511)
        data['stations'].append(s)
        data.update(hits3=int(np.count_nonzero(masks[0])),hits100=int(np.count_nonzero(masks[1])))
        print(str(out),data['hits3']/10000,'% within 3 mm',flush=True)
        with (out/'map.bin').open('wb') as f:
            saved.tofile(f)
            masks.tofile(f)
        (out/'results.json').write_text(json.dumps(data,allow_nan=False))
        fixed_record(out,data)

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--refined',action='store_true')
    parser.add_argument('--workers',type=int,default=4)
    run(**vars(parser.parse_args()))
