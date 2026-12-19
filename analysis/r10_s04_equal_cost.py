"""Matched one-sweep whole-object counterfactual from immutable first-pass data."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from .r08_audit import check,sha,read,score_instance,se
from .r09_detail_campaign_audit import baseline_data
from .r10_s04_audit import original_points,fresh_points,Recovery,summary
from rebuild import r08_compact as compact


def run(fixed,alternative,cache,baseline_path,single_path,output,hitset):
    start=time.monotonic()
    baseline=read(baseline_path);single=read(single_path)
    bases=baseline_data(cache,fixed,baseline)
    meta,packed=bases[0]
    base=np.unpackbits(packed,axis=1).astype(bool)
    s=score_instance()
    template=s.summary()
    spans=[(r,z) for r,z in compact._spans(fixed,compact.load(fixed)) if r.name=='pass0']
    root,span=next((r,z) for r,z in spans if z['id']==4)
    # Both individual S04 point-cloud evaluations showed every return accepted.
    # Exact coverage-only distances therefore preserve the verified denominator.
    old_rec=Recovery(s.surface,base)
    for p in original_points(root,span):
        old_rec.update(p)
    old=base&~old_rec.remaining
    check(old.sum(1).tolist()==[single['original_pass0']['coverage'][f'{r}mm']['hits'] for r in se.RADII],
          'Old S04 single coverage differs from verified receipt')
    fresh=read(alternative/'result.json')
    new_rec=Recovery(s.surface,np.ones_like(base))
    for p in fresh_points(alternative,fresh):
        new_rec.update(p)
    new=~new_rec.remaining
    check(new.sum(1).tolist()==[single['fresh_relocated']['coverage'][f'{r}mm']['hits'] for r in se.RADII],
          'Relocated single coverage differs from verified receipt')
    print('Verified individual exact hitsets',old.sum(1),new.sum(1),flush=True)
    recovery=Recovery(s.surface,old)
    for root,span in spans:
        if span['id']==4:
            continue
        if not recovery.remaining.any():
            break
        for p in original_points(root,span):
            recovery.update(p)
        print('Original pass0 retained S%02d'%span['id'],recovery.remaining.sum(1),flush=True)
    other=base&~recovery.remaining
    check(np.array_equal(other|old,base),'Original equal-cost union differs')
    original=summary(template,base,meta['total'],meta['accepted'],meta['ss'])
    old_stats=single['original_pass0']['points'];new_stats=single['fresh_relocated']['points']
    other_n=meta['total']-old_stats['total'];other_a=meta['accepted']-old_stats['accepted']
    other_ss=meta['ss']-old_stats['accepted']*(old_stats['rms_point_to_mesh_mm']/1000)**2
    without=summary(template,other,other_n,other_a,other_ss)
    merged=summary(template,other|new,other_n+new_stats['total'],other_a+new_stats['accepted'],
                   other_ss+new_stats['accepted']*(new_stats['rms_point_to_mesh_mm']/1000)**2)
    result=dict(original=original,without_S04=without,relocated_same_one_sweep=merged,
                delta_percentage_points={k:(merged['coverage'][k]['hits']-original['coverage'][k]['hits'])/10000
                                         for k in original['coverage']},
                unique_old_hits=recovery.remaining.sum(1).tolist(),rays_per_head=80555*32446,heads=15,
                wall_s=time.monotonic()-start,sample_sha256=baseline['sample_sha256'],
                limitation='Same total 15 native sweeps, 14 unchanged original scene clouds and one relocated fresh scene cloud. A full new layout would remeasure all heads because fixture occlusion may change.')
    arrays=np.packbits(np.stack((old,new,other)),axis=2)
    with hitset.open('xb') as f:
        np.savez_compressed(f,bits=arrays,metadata=json.dumps(dict(order=['old_S04','new_S04','other_heads'],
                  sample_sha256=result['sample_sha256'],bits_sha256=hashlib.sha256(arrays).hexdigest(),result=result)))
    result['hitset_sha256']=sha(hitset)
    with output.open('x',encoding='utf8') as f:
        json.dump(result,f,indent=2)
    print(json.dumps(result),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('fixed','alternative','baseline_cache','baseline_receipt','single_receipt','output','hitset'):
        p.add_argument(k,type=Path)
    a=p.parse_args();run(a.fixed,a.alternative,a.baseline_cache,a.baseline_receipt,a.single_receipt,a.output,a.hitset)
