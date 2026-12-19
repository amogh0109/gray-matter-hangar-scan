"""Independent whole-object incremental audit over sealed adaptive detail stages."""
import argparse
import json
from pathlib import Path
import time
import numpy as np
from .r09_detail_audit import initial,detail
from .r08_audit import check,sha,read,REF


def disjoint(a,b):
    return a[1]<=b[0] or b[1]<=a[0] or a[3]<=b[2] or b[3]<=a[2]


def run(out,prior,cache,fixed,baseline,previous_audit):
    tick=time.monotonic()
    former=read(prior/'result.json')
    stage=read(out/'result.json')
    plan=read(out/'plan.json')
    check(stage['engine']==former['engine']=='mujoco_warp.rays' and
          stage['baseline_sha256']==former['baseline_sha256']==baseline['run_sha256']==sha(fixed/'run.json')
          and stage['source_sha256']==former['source_sha256']==sha(REF),'Changed physical input')
    check(stage['prior_sha256']==plan['prior_sha256']==sha(prior/'result.json')==previous_audit['detail_sha256']
          and stage['plan_sha256']==sha(out/'plan.json'),'Changed sealed plan or prior')
    for root,record in ((prior,former),(out,stage)):
        for file,h in record['sha256'].items():
            check(sha(root/file)==h,'Changed measured file')
        seating=read(root/'physics-seating.json')
        check(seating['verified'] and not seating['collisions'],'Fixture contact')
    s=initial(cache,fixed,baseline)
    old_rows=[r for r in former['points'] if r['branch']=='target']
    for r in old_rows:
        detail(prior,r,s)
    previous=s.summary()
    check(previous==previous_audit['branches']['target']['combined'],'Previous adaptive replay differs')
    ss_before=s.sum_sq
    rows=stage['points']
    check(len(rows)==len(plan['windows']),'Incomplete adaptive stage')
    for i,(row,choice) in enumerate(zip(rows,plan['windows'],strict=True)):
        check(row['window_id']==i and row['id']==choice['sid'] and row['window']==choice['window']
              and row['rays']==plan['window_cells'] and
              all(r['id']!=row['id'] or disjoint(r['window'],row['window']) for r in [*old_rows,*rows[:i]]),
              'Unexpected/overlapping native window')
        check(read(out/f"adaptive-{i:02}-S{row['id']:02}.json")==row,'Missing window receipt')
        nav_root=prior if row['calibration_source']=='prior' else out
        detail(out,row,s,nav_root)
        print('Verified window',i+1,row['points'],flush=True)
    stats=s.summary()
    points=stats['points']
    before=previous['points']
    accepted=points['accepted']-before['accepted']
    extra_rms=float(np.sqrt(max(0,s.sum_sq-ss_before)/accepted)*1000) if accepted else None
    return dict(fixed=baseline['fixed'],prior_adaptive=previous,combined=stats,
        incremental_rays=sum(r['rays'] for r in rows),extra_total=points['total']-before['total'],
        extra_accepted=accepted,extra_dropped=points['dropped']-before['dropped'],extra_rms_mm=extra_rms,
        marginal_percentage_points={k:(v['hits']-previous['coverage'][k]['hits'])/10000
                                    for k,v in stats['coverage'].items()},
        delta_from_fixed_percentage_points={k:(v['hits']-baseline['fixed']['coverage'][k]['hits'])/10000
                                            for k,v in stats['coverage'].items()},
        stage_sha256=sha(out/'result.json'),prior_sha256=sha(prior/'result.json'),
        fixed_sha256=baseline['run_sha256'],sample_sha256=baseline['sample_sha256'],
        wall_s=time.monotonic()-tick,metric='Whole-object, seed 42, same 1M area samples. >100mm excluded.')


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('out','prior','cache','fixed','baseline','previous_audit','output'):
        p.add_argument(name,type=Path)
    a=p.parse_args()
    result=run(a.out,a.prior,a.cache,a.fixed,read(a.baseline),read(a.previous_audit))
    with a.output.open('x',encoding='utf8') as f:
        json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(result,indent=2),flush=True)
