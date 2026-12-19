"""Offline union after isolated P40 exposure. Never used to select any exposure."""
from pathlib import Path
import hashlib
import sys
import time
import numpy as np
import json
from stream_eval import check,read_json,sha,header
from stream_replicates import samples,Hits,igl
from stream_union import load_cache,resolve_cache,REF,HERE


def repeat_blocks(out,diag):
    tag='S%02d'%diag['station']
    path=out/f'evidence/{tag}.bin'
    nav=out/f'evidence/{tag}.npz'
    check(sha(path)==diag['raw_sha256'] and sha(nav)==diag['index_sha256'],'repeat source')
    with np.load(nav) as z:
        az,el,R,t=z['full_azimuth'],z['full_elevation'],z['rotation'],z['origin']
    ca,sa,ce,se=np.cos(az),np.sin(az),np.cos(el),np.sin(el)
    h=hashlib.sha256()
    count=0
    prev=-1
    with path.open('rb') as f:
        while True:
            rec=np.fromfile(f,dtype=[('k','<u4'),('r','<f4')],count=100000)
            if not len(rec):
                break
            k,r=rec['k'],rec['r']
            check(k[0]>prev and np.all(k[1:]>k[:-1]) and np.all((.4<=r)&(r<=120)),'observation')
            prev=int(k[-1])
            i,j=np.divmod(k,len(el))
            xy=r*ce[j]
            cloud=(np.column_stack((xy*ca[i],xy*sa[i],r*se[j]))@R.T+t).astype('<f4')
            h.update(cloud)
            count+=len(rec)
            yield cloud
    check(h.hexdigest()==diag['xyz_sha256'] and count==diag['retained'],'repeat payload')


def compare(root,out,target):
    tic=time.monotonic()
    diag=read_json(out/'repeat.json')
    metadata=read_json(HERE/'coverage07/surface.json')
    audit=HERE/'history'/metadata['paired_receipt']
    check(sha(audit)==metadata['paired_sha256'],'audit')
    pair=read_json(audit)
    base=audit.parent/pair['baseline']
    check(sha(base)==pair['baseline_sha256'],'baseline')
    fixed=read_json(base)
    m,bits=load_cache(resolve_cache(fixed['cache_file']))
    check(m['audit']==fixed['provenance'] and m['bit_sha256']==metadata['fixed_bitset_sha256'],'fixed')
    fixed_flags=np.unpackbits(bits,axis=1).sum(axis=0,dtype=np.uint8)
    binfile=HERE/'coverage07/surface.bin'
    check(sha(binfile)==metadata['sha256'],'labels')
    flags=2-np.fromfile(binfile,'<u4').reshape(-1,4)[:,3].astype(np.uint8)
    check(hashlib.sha256(np.packbits(np.stack([flags>=2,flags>=1]),axis=1)).hexdigest()==
          metadata['merged_bitset_sha256'] and np.all(flags>=fixed_flags),'packed labels')
    check(diag['source_mesh_sha256']==sha(REF)==pair['mesh_sha256'],'mesh')
    draw,area=samples(*igl.read_triangle_mesh(str(REF)),42)
    check(hashlib.sha256(draw).hexdigest()==metadata['original_sample_f64_sha256'],'draw')
    score=Hits(draw)
    result=dict(source_run=pair['run'],sample_sha256=metadata['original_sample_f64_sha256'],
                repeat=diag,measurements={},seed=42,n=len(draw),area_m2=area)
    def tally(name,mask):
        d=dict(hits3=int(np.sum(mask==2)),hits100=int(np.sum(mask>=1)))
        result['measurements'][name]=d
        print(name,d,flush=True)
    for p in repeat_blocks(out,diag):
        score.add(p)
    repeat=score.flags.copy()
    tally('fixed16_plus_repeat',np.maximum(fixed_flags,repeat))
    tally('merged_plus_repeat',np.maximum(flags,repeat))
    tally('repeat',repeat)
    score.flags.fill(0)
    score.refresh()
    check(sha(root/'run.json')=='db0c80d70a52b018385806c74c4963e6c2de48a8f15216a768e34f955d9ad3f9','run')
    source=root/'scan.ply'
    check(sha(source)==pair['sha256']['scan.ply'],'original measurement hash')
    with source.open('rb') as f:
        header(f,source)
        for s in read_json(root/'run.json')['stations'][:2]:
            remaining=s['points']
            while remaining:
                n=min(remaining,100000)
                p=np.fromfile(f,dtype='<f4',count=n*3).reshape(n,3)
                score.add(p)
                remaining-=n
            if s['id']==1:
                tally('initial',score.flags)
                tally('initial_plus_repeat',np.maximum(score.flags,repeat))
            else:
                tally('initial_plus_second',score.flags)
    result['elapsed_s']=time.monotonic()-tic
    with target.open('x') as f:
        json.dump(result,f,indent=2)
    print('verified',target,flush=True)


if __name__=='__main__':
    compare(*map(Path,sys.argv[1:]))
