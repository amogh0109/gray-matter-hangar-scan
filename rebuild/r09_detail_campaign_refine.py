"""Fill remaining measured-deficient anchors with smaller native detail windows."""
import argparse
import json
import math
from pathlib import Path
import time
import numpy as np
from .r08_capture import digest,require,save
from . import r08_compact as compact
from .r09_density_probe import neighborhoods,support
from .r09_detail_plan import COLS,ROWS,WIDTH,PITCH,disjoint
from .r09_detail_campaign import campaign,merge_detail

SMALL=895


def rectangle(center,station,width):
    local=(center-np.asarray(station['xyz']))@np.asarray(station['rotation'])
    c=round(math.atan2(local[1],local[0])%math.tau/PITCH)%COLS
    r=round((math.atan2(local[2],np.hypot(*local[:2]))-math.radians(-55))/PITCH-.5)
    c0=c-width//2
    r0=r-width//2
    if not (0<=c0<c0+width<=COLS and 0<=r0<r0+width<=ROWS):
        return None
    return [c0,c0+width,r0,r0+width]


def refine(fixed,initial,stages,large_plan,count):
    start=time.monotonic()
    plan=json.loads(large_plan.read_bytes())
    old,manifests=campaign(fixed,initial,stages)
    require(plan['campaign']==manifests and plan['baseline_sha256']==digest(fixed/'run.json'),
            'Changed campaign source')
    known=compact.load(fixed)
    heads={r['id']:r for r in known['stations']}
    chosen=plan['windows']
    used={r for w in chosen for r in w['distinct_deficient_anchors']}
    remaining=[d for d in plan['diagnostics'] if d['row'] not in used and
            d['status']=='measured planar support proxy' and d['max_nearest_m']>.003 and
            (d['cross_head_offset_m'] or 0)<=.003]
    rows=[d['row'] for d in remaining]
    anchors=compact.take_xyz(fixed,rows)
    candidates=[]
    for begin in range(0,len(anchors),128):
        batch=anchors[begin:begin+128]
        data=merge_detail(batch,neighborhoods(fixed,batch),old)
        for i,(p,ids,incomplete) in enumerate(data):
            center=batch[i]
            metric=support(center,p,ids,incomplete,heads)
            if metric['status']!='measured planar support proxy' or metric['max_nearest_m']<=.003:
                continue
            for sid in np.unique(ids):
                if np.sum(ids==sid)<5:
                    continue
                head=heads[int(sid)]
                w=rectangle(center,head,SMALL)
                if w is None or any(x['sid']==sid and not disjoint(x['window'],w) for x in chosen):
                    continue
                v=center-np.asarray(head['xyz'])
                d=np.linalg.norm(v)
                cos=abs(v@np.asarray(metric['normal']))/d
                if cos<.15:
                    continue
                overlap=[r for _,r,_ in old if r['id']==sid and not disjoint(w,r['window'])]
                urgency=metric['native_density_urgency']+max(0,metric['max_nearest_m']/.003-1)
                quality=1/(1+d*PITCH/(.003*cos))
                candidates.append(dict(sid=int(sid),row=rows[begin+i],anchor=center.tolist(),window=w,
                    window_cells=SMALL**2,metric=metric,quality=float(quality),urgency=float(urgency),
                    reobserve=bool(overlap),previous_overlap_count=len(overlap)))
    for c in candidates:
        neighbors=[p for p in candidates if p['sid']==c['sid'] and
                   abs(p['window'][0]-c['window'][0])<SMALL//2 and
                   abs(p['window'][2]-c['window'][2])<SMALL//2]
        c['support']={p['row']:p['urgency']*p['quality'] for p in neighbors}
    n_large=len(chosen)
    for w in chosen:
        w['window_cells']=WIDTH**2
    # Prefer unused actual angular windows, then justified repeated prior areas.
    for repeat in (False,True):
        while len(chosen)<count:
            valid=[c for c in candidates if c['reobserve']==repeat and
                   all(p['sid']!=c['sid'] or disjoint(c['window'],p['window']) for p in chosen)]
            if not valid:
                break
            best=max(valid,key=lambda c:(sum(v for r,v in c['support'].items() if r not in used)/c['window_cells'],
                                         -c['sid'],-c['row']))
            gain={r:v for r,v in best['support'].items() if r not in used}
            if not gain:
                break
            used.update(gain)
            chosen.append({**{k:v for k,v in best.items() if k!='support'},
                           'priority_gain':sum(gain.values()),'distinct_deficient_anchors':list(gain)})
    plan.update(windows=chosen,window_profiles=[WIDTH,SMALL],window_cells_total=sum(w['window_cells'] for w in chosen),
                unique_deficient_anchors=len(used),reobserved_windows=sum(w['reobserve'] for w in chosen),
                large_windows=n_large,small_windows=len(chosen)-n_large,
                remaining_candidate_count=len(candidates),refinement_wall_s=time.monotonic()-start,
                original_plan_sha256=digest(large_plan))
    return plan


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('fixed','initial','large_plan','output'):
        p.add_argument(k,type=Path)
    p.add_argument('--prior-stage',action='append',type=Path,default=[])
    p.add_argument('--windows',type=int,default=96)
    a=p.parse_args()
    require(1<=a.windows<=96,'Bounded detail refinement')
    result=refine(a.fixed,a.initial,a.prior_stage,a.large_plan,a.windows)
    save(a.output,result)
    print('Frozen size-diverse windows',result['large_windows'],result['small_windows'],
          result['window_cells_total'],result['unique_deficient_anchors'],flush=True)
