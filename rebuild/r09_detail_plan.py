"""Frozen measured-only P40 native detail-window trial design."""
import argparse
import json
from pathlib import Path
import math
import numpy as np
from . import r08_compact as compact
from .r08_capture import digest,save
from .r09_density_probe import neighborhoods,support

COLS,ROWS=80555,32446
WIDTH=1790
PITCH=2*np.pi/COLS


def window(anchor,station):
    local=(anchor-np.asarray(station['xyz']))@np.asarray(station['rotation'])
    col=int(round(math.atan2(local[1],local[0])%math.tau/PITCH))%COLS
    row=int(round((math.atan2(local[2],np.hypot(*local[:2]))-math.radians(-55))/PITCH-.5))
    if not 0<=row<ROWS:
        return None
    # Fixed-width native rectangle, bounded in elevation and kept seam-free.
    c0=col-WIDTH//2
    r0=row-WIDTH//2
    if c0<0 or c0+WIDTH>COLS:
        return None
    if r0<0 or r0+WIDTH>ROWS:
        return None
    return [c0,c0+WIDTH,r0,r0+WIDTH]


def disjoint(a,b):
    return (a[1]<=b[0] or b[1]<=a[0] or a[3]<=b[2] or b[3]<=a[2])


def plan(fixed,count=4):
    fixed=Path(fixed)
    report=compact.load(fixed)
    if not 1<=count<=6:
        raise ValueError('Bounded detail comparison supports one to six pairs')
    # Deterministically selected measured anchors across the entire fixed output.
    rows=np.linspace(0,report['points']-1,384,dtype=np.int64)
    centers=compact.take_xyz(fixed,rows)
    stations={s['id']:s for s in report['stations']}
    data=[]
    for start in range(0,len(centers),128):
        data.extend(neighborhoods(fixed,centers[start:start+128]))
    candidates=[]
    for i,(points,heads,incomplete) in enumerate(data):
        metric=support(centers[i],points,heads,incomplete,stations)
        if metric['status']!='measured planar support proxy':
            continue
        for sid in np.unique(heads):
            if np.sum(heads==sid)<5:
                continue
            head=stations[int(sid)]
            w=window(centers[i],head)
            if w is None:
                continue
            ray=centers[i]-np.asarray(head['xyz'])
            r=float(np.linalg.norm(ray))
            incidence=abs(ray@np.asarray(metric['normal']))/r
            if incidence<.15:
                continue
            candidates.append(dict(sid=int(sid),row=int(rows[i]),anchor=centers[i].tolist(),
                window=w,metric=metric,range_m=r,incidence_cosine=float(incidence),
                projected_pitch_mm=float(1000*r*PITCH/incidence)))
    # A window can serve several measured weak anchors. Each source row may
    # contribute only once to a targeted branch.
    for c in candidates:
        v=[p for p in candidates if p['sid']==c['sid'] and
           abs(p['window'][0]-c['window'][0])<WIDTH//2 and
           abs(p['window'][2]-c['window'][2])<WIDTH//2 and p['metric']['q90_nearest_m']>.003]
        c['supported_weak_rows']=[p['row'] for p in v]
        c['priority_sum']=float(sum(p['metric']['native_density_urgency'] for p in v))
    ranking=sorted(candidates,key=lambda x:(-x['priority_sum'],x['metric']['q90_nearest_m']<=.003,
                                           x['projected_pitch_mm'],x['sid'],x['row']))
    pairs=[]
    used=set()
    for target in ranking:
        sid=target['sid']
        if sid in used or target['metric']['q90_nearest_m']<=.003:
            continue
        if any(set(target['supported_weak_rows'])&set(p['target']['supported_weak_rows']) for p in pairs):
            continue
        controls=[c for c in candidates if c['sid']==sid and
                  disjoint(c['window'],target['window'])]
        if not controls:
            continue
        # Ordinary control matches head, range and incidence strata without
        # inspecting density or estimated improvement.
        controls.sort(key=lambda x:(abs(x['range_m']-target['range_m'])/10+
                                    abs(x['incidence_cosine']-target['incidence_cosine']),
                                    x['row']))
        control=controls[0]
        pairs.append(dict(target=target,control=control))
        used.add(sid)
        if len(pairs)==count:
            break
    if not pairs:
        raise ValueError('No observed deficient/control pair in bounded anchor set')
    return dict(fixed_manifest_sha256=digest(fixed/'run.json'),fixed_rows=report['points'],
                native_grid=[COLS,ROWS],window_width=WIDTH,window_cells=WIDTH**2,
                candidates_examined=len(rows),eligible_view_candidates=len(candidates),pairs=pairs,
                planning='Measured native support, no evaluator or object geometry',
                phase='Native inferred grid, no phase staggering claimed')


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('fixed',type=Path)
    p.add_argument('output',type=Path)
    p.add_argument('--pairs',type=int,default=4)
    args=p.parse_args()
    result=plan(args.fixed,args.pairs)
    save(args.output,result)
    print(json.dumps(dict(pairs=len(result['pairs']),cells=result['window_cells'],
                          candidates=result['eligible_view_candidates']),indent=2))
