"""Independent paired whole-object assessment of the three tiny equal-ray arms."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import numpy as np

from .r08_audit import check,read,sha,score_instance,se,REF
from .r09_detail_stage_audit import disjoint
from .r10_incremental_campaign import MeasuredCalibrationCache


def run(out,plan_path,prior_cache,cache_sha,roots,output,hitsets):
    tick=time.monotonic()
    record=read(out/'result.json');plan=read(plan_path)
    with np.load(prior_cache,allow_pickle=False) as z:
        meta=json.loads(str(z['metadata']));base=z['bits']
    check(sha(prior_cache)==cache_sha and hashlib.sha256(base).hexdigest()==meta['bits_sha256'] and
          meta['campaign_sha256']==record['campaign_sha256']==[sha(r/'result.json') for r in roots],
          'Changed frozen prior hitsets or campaign')
    check(record['status']=='complete' and record['plan_sha256']==sha(plan_path) and
          record['source_sha256']==sha(REF) and record['engine']=='mujoco_warp.rays' and
          record['request_sha256']==sha(out/'request.json') and
          record['seating_sha256']==sha(out/'physics-seating.json'),'Changed trial source')
    seats=read(out/'physics-seating.json')
    check(seats['verified'] and not seats['collisions'] and len(seats['planned_seating'])==45,'Invalid seating')
    old=[]
    for i,root in enumerate(roots):
        old.extend(r for r in read(root/'result.json')['points'] if i>0 or r['branch']=='target')
    check(len(old)==369,'Missing original detail provenance')
    scores=[];masks=[];cache=MeasuredCalibrationCache();baseline=meta['summary'];sequences=set()
    for arm_ref in record['arms']:
        width=arm_ref['width'];folder=out/str(width);arm=read(folder/'result.json')
        check(sha(folder/'result.json')==arm_ref['sha256'] and arm['engine']=='mujoco_warp.rays' and
              arm['rays']==1_605_632 and width==arm['width'] and arm['sequence'] not in sequences,
              'Arm changed or unequal rays')
        sequences.add(arm['sequence'])
        for name,h in arm['sha256'].items():
            check(sha(folder/name)==h,'Altered arm evidence')
        s=score_instance()
        expected=plan['branches'][str(width)]
        check(len(arm['points'])==len(expected),'Incomplete arm')
        for i,row in enumerate(arm['points']):
            w=expected[i]
            check(row['window_id']==i and row['window']==w['window'] and row['id']==w['sid'] and
                  row['rays']==w['window_cells'] and row['noise_sequence']==arm['sequence'] and
                  row['reobserve']==w['reobserve'],'Changed frozen arm')
            overlaps=[r for r in old if r['id']==row['id'] and not disjoint(r['window'],row['window'])]
            check(len(overlaps)==w['previous_overlap_count'] and
                  all(r['noise_sequence']!=row['noise_sequence'] for r in overlaps),'Duplicate earlier native measurements')
            nav=Path(row['calibration_root']).resolve()
            check(nav in [r.resolve() for r in roots],'Unknown measured calibration provenance')
            cache.check_detail(folder,row,s,nav)
        new=s.summary()['points'];check(new['total']==arm['retained'],'Arm point count')
        for radius,bits in zip(se.RADII,base):
            hit=np.unpackbits(bits).astype(bool);s.best[hit]=np.minimum(s.best[hit],radius/1000)
        p=baseline['points'];s.total+=p['total'];s.accepted+=p['accepted'];s.sum_sq+=p['accepted']*(p['rms_point_to_mesh_mm']/1000)**2
        union=s.summary();masks.append(np.stack([np.packbits(s.best<=r/1000) for r in se.RADII]))
        scores.append(dict(width=width,windows=len(expected),rays=arm['rays'],fresh_noise_sequence=arm['sequence'],
                           wall_s=arm['wall_s'],new_points=new,combined=union,
                           gain_percentage_points={k:(union['coverage'][k]['hits']-baseline['coverage'][k]['hits'])/10000
                                                   for k in union['coverage']}))
        print(width,scores[-1]['gain_percentage_points'],new,flush=True)
    for nav,h in cache.models:
        check(sha(nav)==h,'Changed measured nav cache')
    bits=np.stack(masks)
    with hitsets.open('xb') as f:
        np.savez_compressed(f,bits=bits,metadata=json.dumps(dict(widths=[r['width'] for r in scores],
            sample_sha256=meta['sample_sha256'],base_cache_sha256=cache_sha,bits_sha256=hashlib.sha256(bits).hexdigest())))
    result=dict(baseline=baseline,arms=scores,trial_sha256=sha(out/'result.json'),plan_sha256=sha(plan_path),
                sample_sha256=meta['sample_sha256'],prior_cache_sha256=cache_sha,hitset_sha256=sha(hitsets),
                equal_rays_per_arm=1_605_632,unique_reestimated_navigations=len(cache.models),wall_s=time.monotonic()-tick,
                qualification='Small conditional engineering capture; firmware minimum, exact phase, seek and elapsed instrument time remain unverified. Arms remain separate and compared with identical base, no selection feedback.')
    with output.open('x',encoding='utf8') as f:
        json.dump(result,f,indent=2)
    print(json.dumps(result),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('out','plan','prior_cache','output','hitsets'):
        p.add_argument(k,type=Path)
    p.add_argument('roots',type=Path,nargs='+');p.add_argument('--cache-sha',required=True)
    a=p.parse_args();run(a.out,a.plan,a.prior_cache,a.cache_sha,a.roots,a.output,a.hitsets)
