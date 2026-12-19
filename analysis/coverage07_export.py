"""Release07 post-run surface classes. Never import from a scanner or planner."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from plyfile import PlyData
from scipy.spatial import cKDTree

from . import stream_eval as se
from .stream_union import load_cache,resolve_cache,REF,HERE

RUN='edc4a7e5d4bd0ad6ec7603dc'
PAIR=HERE/'history'/f'20261217-054714-861695-safety-pair-{RUN}.json'
PAIR_SHA='ec678ee52df4fda12a7d70a87a9240e597a6a5f6b19101a8da159541e142b92a'
LABELS=['Within 3 mm','Over 3 mm through 100 mm','Missed beyond 100 mm']
HEX=['#22D3B0','#FFB32E','#FF386B']
RGB=np.array([list(bytes.fromhex(c[1:])) for c in HEX],dtype='u1')
FORMAT=np.dtype([('xyz','<f4',(3,)),('class','<u4')])
PLY=np.dtype([('xyz','<f4',(3,)),('rgb','u1',(3,))])
PLY_NAME='assessment-only-do-not-submit.ply'


def digest(data):
    return hashlib.sha256(data).hexdigest()


def classify(root):
    se.check(se.sha(PAIR)==PAIR_SHA,'Changed paired receipt')
    pair=se.read_json(PAIR)
    baseline=PAIR.parent/pair['baseline']
    se.check(se.sha(baseline)==pair['baseline_sha256'],'Changed baseline')
    fixed=se.read_json(baseline)
    se.check(RUN==pair['run']==fixed['run'] and pair['fixed']==fixed['fixed'] and
             pair['mesh_sha256']==fixed['mesh_sha256']==se.sha(REF),'Different scan or object')
    summary=se.read_json(root/'summary.json')
    mobile=root/'mobile.ply'
    se.check(se.sha(root/'summary.json')==pair['provenance']['summary_sha256'] and
             summary['merged_sha256']==pair['sha256']['merged.ply'] and
             summary['fixed_sha256']==pair['sha256']['scan.ply']==fixed['sources'][0]['sha256'] and
             summary['mobile_sha256']==pair['sha256']['mobile.ply']==se.sha(mobile),'Changed components')
    cache=resolve_cache(fixed['cache_file'])
    meta,bits=load_cache(cache)
    se.check(meta['role']=='fixed' and meta['sources']==fixed['sources'] and
             meta['audit']==fixed['provenance'] and meta['mesh_sha256']==pair['mesh_sha256'] and
             meta['cloud_sha256']==fixed['xyz_sha256'],'Different cached shot')
    masks=np.unpackbits(bits,axis=1).astype(bool)
    score=se.Score(REF,workers=1)
    sample_hash=digest(score.surface.astype('<f8',copy=False))
    se.check(sample_hash==pair['provenance']['sample_xyz_f64le_sha256']==
             fixed['provenance']['sample_xyz_f64le_sha256'],'Changed sample identities')
    for xyz in se.blocks(mobile):
        score.update(xyz)
    se.check(score.summary()['points']==pair['mobile_point_errors'] and
             se.sha(mobile)==summary['mobile_sha256'],'Mobile error or identity mismatch')
    se.check(tuple(se.RADII)==(3,100) and se.SAMPLES==1000000 and se.SEED==42,'Wrong protocol')
    updated=masks|(score.best[None,:]<=np.array([[.003],[.100]]))
    for i,radius in enumerate(se.RADII):
        k=f'{radius}mm'
        se.check(masks[i].sum()==pair['fixed']['coverage'][k]['hits'] and
                 updated[i].sum()==pair['merged']['coverage'][k]['hits'] and
                 (updated[i]&~masks[i]).sum()==pair['gain'][k]['additional_hits'],'Wrong hit set size')
    se.check(not (updated[0]&~updated[1]).any(),'Non-nested thresholds')
    # Independent union check. A mobile point within 100 mm of a reference
    # sample is necessarily within 100 mm of the mesh containing that sample.
    # A full-tree query without the triangle prefilter must give the same union.
    with mobile.open('rb') as f:
        n=se.header(f,mobile)
        points=np.fromfile(f,dtype='<f4',count=3*n).reshape(n,3)
    tree=cKDTree(points,balanced_tree=False,compact_nodes=False)
    for start in range(0,se.SAMPLES,50000):
        sl=slice(start,start+50000)
        dist=tree.query(score.surface[sl],distance_upper_bound=np.nextafter(.1,np.inf),workers=1)[0]
        for i,cutoff in enumerate((.003,.1)):
            np.testing.assert_array_equal(updated[i,sl],masks[i,sl]|(dist<=cutoff))
    c=(~updated[0]).astype('<u4')+(~updated[1]).astype('<u4')
    counts=np.bincount(c,minlength=3).tolist()
    se.check(counts==[903073,96252,675],'Unexpected exclusive counts')
    info=dict(run_id=RUN,counts=counts,sample_count=len(c),seed=se.SEED,
              labels=LABELS,colors=HEX,thresholds_mm=list(se.RADII),
              cumulative_hits=updated.sum(axis=1).tolist(),record_bytes=16,
              format='little-endian float32 x,y,z in metres + uint32 class, Z up',
              role='Offline reference surface assessment only. Never submit or use for sensing.',
              paired_receipt=PAIR.name,paired_sha256=PAIR_SHA,
              original_sample_f64_sha256=sample_hash,fixed_bitset_sha256=meta['bit_sha256'],
              merged_bitset_sha256=digest(np.packbits(updated,axis=1)),
              merged_ply_sha256=summary['merged_sha256'],mobile_ply_sha256=summary['mobile_sha256'],
              reference_sha256=pair['mesh_sha256'],class_u32_sha256=digest(c),
              ply=PLY_NAME,classification='Float64 before display rounding. Full mobile tree vs filtered union identical.')
    return score.surface.astype('<f4'),c,info


def export(root,dest):
    dest.mkdir(parents=True,exist_ok=True)
    binary,ply,manifest=dest/'surface.bin',dest/PLY_NAME,dest/'surface.json'
    se.check(not any(p.exists() for p in (binary,ply,manifest)),'Choose a fresh output')
    xyz,c,info=classify(root)
    buf=np.empty(len(c),dtype=FORMAT)
    buf['xyz'],buf['class']=xyz,c
    rgb=np.empty(len(c),dtype=PLY)
    rgb['xyz'],rgb['rgb']=xyz,RGB[c]
    header=('ply\nformat binary_little_endian 1.0\n'
            'comment POST-RUN ASSESSMENT ONLY - DO NOT SUBMIT - reference samples, metres, Z up\n'
            +''.join(f'comment class {i} {h} {label}\n' for i,(h,label) in enumerate(zip(HEX,LABELS)))
            +f'element vertex {len(c)}\nproperty float x\nproperty float y\nproperty float z\n'
             'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
    with ply.open('xb') as f:
        f.write(header.encode('ascii'))
        rgb.tofile(f)
    with binary.open('xb') as f:
        buf.tofile(f)
    se.check(binary.stat().st_size==16*len(c),'Unexpected byte count')
    raw=np.fromfile(binary,dtype=FORMAT)
    np.testing.assert_array_equal(raw['xyz'],xyz)
    np.testing.assert_array_equal(raw['class'],c)
    with ply.open('rb') as f:
        saved=PlyData.read(f,mmap=False)['vertex'].data
    for i,field in enumerate('xyz'):
        np.testing.assert_array_equal(saved[field],xyz[:,i])
    for i,field in enumerate(('red','green','blue')):
        np.testing.assert_array_equal(saved[field],RGB[c,i])
    info.update(sha256=se.sha(binary),ply_sha256=se.sha(ply))
    with manifest.open('x',encoding='utf8') as f:
        json.dump(info,f,allow_nan=False,indent=2)
    se.check(se.read_json(manifest)==info,'Manifest readback failed')
    print(json.dumps(info,indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    parser.add_argument('--dest',type=Path,default=HERE/'coverage07')
    args=parser.parse_args()
    export(args.root,args.dest)
