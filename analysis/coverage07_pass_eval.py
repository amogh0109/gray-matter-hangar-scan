"""One-way postprocessing of closed exposure records. No imports from acquisition."""
import argparse
import hashlib
from pathlib import Path
import time
import json
import numpy as np
from coverage07_repeat_eval import repeat_blocks, read_json, sha, check, HERE, REF, samples, igl
from stream_replicates import Hits
from stream_union import load_cache,resolve_cache

IDS=[*range(1,10),*range(11,18)]

def initial_state():
    meta=read_json(HERE/'coverage07/surface.json')
    pairfile=HERE/'history'/meta['paired_receipt']
    check(sha(pairfile)==meta['paired_sha256']=='ec678ee52df4fda12a7d70a87a9240e597a6a5f6b19101a8da159541e142b92a','receipt')
    pair=read_json(pairfile)
    basefile=pairfile.parent/pair['baseline']
    check(sha(basefile)==pair['baseline_sha256'],'original audit')
    original=read_json(basefile)
    m,bits=load_cache(resolve_cache(original['cache_file']))
    check(m['audit']==original['provenance'] and m['bit_sha256']==meta['fixed_bitset_sha256'],'fixed')
    fixed=np.unpackbits(bits,axis=1).sum(axis=0,dtype=np.uint8)
    path=HERE/'coverage07/surface.bin'
    check(sha(path)==meta['sha256'],'merged labels')
    merged=2-np.fromfile(path,'<u4').reshape(-1,4)[:,3].astype(np.uint8)
    check(hashlib.sha256(np.packbits(np.stack([merged>=2,merged>=1]),axis=1)).hexdigest()==
          meta['merged_bitset_sha256'] and np.all(merged>=fixed),'merged bitset')
    check(sha(REF)==pair['mesh_sha256'],'mesh')
    draw,area=samples(*igl.read_triangle_mesh(str(REF)),42)
    check(hashlib.sha256(draw).hexdigest()==meta['original_sample_f64_sha256'],'draw')
    hit=Hits(draw)
    hit.flags[:]=fixed
    hit.refresh()
    return hit,merged,dict(area_m2=area,n=len(draw),seed=42,sample_sha256=meta['original_sample_f64_sha256'],
                           baseline=pair['run'],exposures=[],cutoff_mm=100,stations=IDS)

def tally(mask):
    return dict(hits3=int((mask==2).sum()),hits100=int((mask>=1).sum()))

def process(root,output,stop,timeout,refit=None):
    hit,merged,report=initial_state()
    report.update(fixed=tally(hit.flags),merged=tally(merged))
    check(report['fixed']==dict(hits3=902338,hits100=998960) and
          report['merged']==dict(hits3=903073,hits100=999325),'initial state')
    if refit:
        from coverage07_wall_fit import transform
        control=read_json(refit.with_suffix('.json'))
        check(sha(refit)==control['hitset_sha256'] and control['sample_sha256']==report['sample_sha256'],'fitted mask')
        with np.load(refit) as f:
            hit.flags[:]=f['fixed']
            merged=f['merged']
        hit.refresh()
        report.update(fixed=tally(hit.flags),merged=tally(merged),refit=control['hitset_sha256'])
        check(report['fixed']==dict(hits3=914030,hits100=998957) and
              report['merged']==dict(hits3=914618,hits100=999322),'fit state')
    base=read_json(root/'repeat01/repeat.json')
    total=0
    for sid in IDS[:stop]:
        folder=root/f'repeat{sid:02}'
        seal=folder/'repeat.json'
        wait=time.monotonic()
        while not seal.exists() and time.monotonic()-wait<timeout:
            time.sleep(4)
        tic=time.monotonic()
        rec=read_json(seal)
        check(rec['profile']==base['profile'] and rec['source_manifest_sha256']==base['source_manifest_sha256']
              and rec['source_mesh_sha256']==sha(REF) and rec['seed']==42017 and rec['station']==sid
              and rec['sequence']==1 and rec['ray_count']==2613687530,'repeat configuration')
        seats=read_json(folder/'physics-seating.json')
        check(seats['verified'] and len(seats['planned_seating'])==48 and not seats['collisions'],'seating')
        before=hit.flags.copy()
        payload=hashlib.sha256()
        if refit:
            model=read_json(folder/'fit.json')
            check(model['measurement_sha256']==rec['index_sha256'],'pose evidence')
        for p in repeat_blocks(folder,rec):
            if refit:
                p=transform(p,model)
            payload.update(p)
            hit.add(p)
        hit.refresh()
        check(np.all(hit.flags>=before),'lost samples')
        total+=rec['retained']
        fixed_now=tally(hit.flags)
        merged_now=tally(np.maximum(hit.flags,merged))
        if sid==1 and not refit:
            check(fixed_now==dict(hits3=910138,hits100=998961) and
                  merged_now==dict(hits3=910795,hits100=999325),'S01 replay')
        row=dict(station=sid,seal_sha256=sha(seal),xyz_sha256=rec['xyz_sha256'],rays=rec['ray_count'],
                 scored_sha256=payload.hexdigest(),fit=model if refit else None,
                 retained=rec['retained'],total_added=total,pose_rms_m=rec['pose_rms_m'],
                 capture_s=rec['elapsed_s'],eval_s=round(time.monotonic()-tic,3),
                 fixed_union=fixed_now,merged_union=merged_now)
        report['exposures'].append(row)
        print(sid,total,fixed_now,merged_now,row['eval_s'],flush=True)
        if output:
            with (output/f'pass-to-S{sid:02}.json').open('x') as f:
                json.dump(report,f,indent=2)
    if stop==len(IDS) and output:
        with (output/'union-hitsets.npz').open('xb') as fp:
            np.savez_compressed(fp,fixed=hit.flags,merged=np.maximum(hit.flags,merged))
    print('verified',len(report['exposures']),flush=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('root',type=Path)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--stop',type=int,default=len(IDS))
    parser.add_argument('--timeout',type=int,default=0)
    parser.add_argument('--refit',type=Path)
    opts=parser.parse_args()
    if opts.output:
        opts.output.mkdir(exist_ok=False)
    process(opts.root,opts.output,opts.stop,opts.timeout,opts.refit)
