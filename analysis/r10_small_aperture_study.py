"""Retrospective measured-only support and timing sensitivity for smaller apertures.

This is a planning comparison, not a sensor capture or evaluator. The exact
minimum P40 aperture and per-window seek time are not verified; these proposed
apertures remain engineering hypotheses pending physical instrument validation.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from rebuild.r08_capture import digest,require
from rebuild import r08_compact as compact
from rebuild.r09_detail_campaign_refine import rectangle
from rebuild.r09_detail_plan import COLS,ROWS,PITCH


def experiment(fixed,plan_path):
    plan=json.loads(plan_path.read_bytes())
    require(plan['baseline_sha256']==digest(fixed/'run.json'),'Changed measured baseline')
    models={s['id']:s for s in compact.load(fixed)['stations']}
    diagnostics={r['row']:r for r in plan['diagnostics']}
    all_ids=sorted({r for w in plan['windows'] for r in w['distinct_deficient_anchors']})
    actual=compact.take_xyz(fixed,all_ids)
    np.testing.assert_array_equal(actual,np.asarray([diagnostics[r]['anchor'] for r in all_ids],np.float32))
    widths=(895,448,224)
    totals={w:dict(weight=0.,anchors=0,rays=0,lower_s=0.,horizontal_s=0.) for w in widths}
    detail=[]
    for w in plan['windows']:
        parent=w['window'];sid=w['sid'];model=models[sid]
        require(parent[1]-parent[0]==895 and parent[3]-parent[2]==895,'Expected 4 degree frozen parent')
        points=[];weights=[]
        for row in w['distinct_deficient_anchors']:
            m=diagnostics[row];anchor=np.array(m['anchor'])
            r=rectangle(anchor,model,895)
            require(r is not None and m['status']=='measured planar support proxy' and m['max_nearest_m']>.003,
                    'Missing measured deficiency support')
            x=r[0]+895//2;y=r[2]+895//2
            points.append((x,y))
            ray=anchor-np.asarray(model['xyz']);d=np.linalg.norm(ray)
            cos=abs(ray@np.asarray(m['normal']))/d
            quality=1/(1+d*PITCH/(.003*cos))
            urgency=m['native_density_urgency']+max(0.,m['max_nearest_m']/.003-1)
            weights.append(urgency*quality)
        xy=np.array(points);weight=np.array(weights)
        np.testing.assert_allclose(weight.sum(),w['priority_gain'],rtol=1e-10,atol=1e-10)
        result=dict(sid=sid,parent=parent,options=[])
        for width in widths:
            chosen=None;best=-1.;keep=None
            # All tested sub-apertures stay inside the acquired parent angular
            # rectangle; only measured parent-support anchor centers can seed.
            for center in xy:
                x=int(np.clip(center[0]-width//2,parent[0],parent[1]-width))
                y=int(np.clip(center[1]-width//2,parent[2],parent[3]-width))
                selected=((xy[:,0]>=x)&(xy[:,0]<x+width)&(xy[:,1]>=y)&(xy[:,1]<y+width))
                value=float(weight[selected].sum())
                if value>best:
                    best=value;chosen=[x,x+width,y,y+width];keep=selected
            row=dict(width=width,window=chosen,weight=best,anchors=int(keep.sum()),rays=width**2,
                     lower_s=3246*width**2/(COLS*ROWS),horizontal_s=3246*width/COLS)
            result['options'].append(row)
            for k in totals[width]:
                totals[width][k]+=row[k]
        detail.append(result)
    base=totals[895]
    for width,row in totals.items():
        row['degrees']=width*360/COLS
        row['fraction_predicted_support']=row['weight']/base['weight']
        row['relative_support_per_ray']=(row['weight']/row['rays'])/(base['weight']/base['rays'])
        row['relative_support_per_time']={}
        for overhead in (0,5,15,30):
            h=overhead*len(detail)
            row['relative_support_per_time'][str(overhead)]={k:(row['weight']/(row[k]+h))/(base['weight']/(base[k]+h))
                    for k in ('lower_s','horizontal_s')}
    return dict(basis_plan_sha256=digest(plan_path),parent_windows=len(plan['windows']),
                measured_support_anchors=len(all_ids),totals=totals,per_window=detail,
                qualification='Retrospective pre-acquisition measured support proxy only. Smaller apertures not acquired and exact firmware aperture/seek limits not verified. Overhead values are hypothetical sensitivity scenarios.')


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('fixed','plan','output'):
        p.add_argument(name,type=Path)
    a=p.parse_args()
    result=experiment(a.fixed,a.plan)
    with a.output.open('x',encoding='utf8') as f:
        json.dump(result,f,indent=2)
    print(json.dumps(result['totals']),flush=True)
