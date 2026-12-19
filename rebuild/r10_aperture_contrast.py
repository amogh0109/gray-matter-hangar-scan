"""Conditional measured-only small-aperture contrast; no sensor acquisition."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import time
import numpy as np

from . import r08_compact as compact
from .r08_capture import digest,require,save
from .r09_density_probe import neighborhoods,support
from .r09_detail_plan import COLS,ROWS,PITCH,disjoint
from .r09_detail_campaign import campaign
from .r09_detail_campaign_refine import rectangle
from .r10_dense_detail_plan import (measured_patches,prefilter,pick_anchors,
                                    prepared_details,merge_prefiltered,select_windows)

WIDTHS=(896,448,224)


def diagnostics_summary(rows):
    resolved=[r for r in rows if r['status']=='measured planar support proxy']
    def quantiles(key):
        v=[r[key] for r in resolved if r.get(key) is not None]
        return np.quantile(v,[.5,.9,.99]).tolist() if v else None
    return dict(anchors=len(rows),resolved=len(resolved),unresolved=len(rows)-len(resolved),
                q90_gap_over_3mm=sum(r.get('q90_nearest_m',0)>.003 for r in resolved),
                maximum_gap_over_3mm=sum(r.get('max_nearest_m',0)>.003 for r in resolved),
                cross_head_over_3mm=sum((r.get('cross_head_offset_m') or 0)>.003 for r in resolved),
                q90_gap_quantiles_m=quantiles('q90_nearest_m'),max_gap_quantiles_m=quantiles('max_nearest_m'),
                optical_sigma_quantiles_m=quantiles('best_expected_optical_normal_sigma_m'),
                measured_neighbor_quantiles=quantiles('measured_neighbors'),
                distinct_head_quantiles=quantiles('distinct_heads'))


def branch_summary(windows):
    rows=defaultdict(lambda:[0,0.,0.,0])
    for w in windows:
        width=w['window'][1]-w['window'][0]
        q=rows[w['sid']];q[0]+=1;q[1]+=3246*w['window_cells']/(COLS*ROWS)
        q[2]+=3246*width/COLS;q[3]+=w['window_cells']
    gain=sum(w['priority_gain'] for w in windows)
    result=dict(windows=len(windows),rays=sum(q[3] for q in rows.values()),predicted_weight=gain,
                distinct_measured_deficient_anchors=len({r for w in windows for r in w['distinct_deficient_anchors']}),
                fresh_rectangles=sum(not w['reobserve'] for w in windows),reobserved=sum(w['reobserve'] for w in windows),
                worst_raw_bytes=8*sum(q[3] for q in rows.values()),
                heads=[dict(id=k,windows=q[0],raster_s=q[1],horizontal_s=q[2],rays=q[3]) for k,q in sorted(rows.items())],
                time_sensitivity={})
    for overhead in (0,5,15,30):
        lower=max((q[1]+q[0]*overhead for q in rows.values()),default=0)
        upper=max((q[2]+q[0]*overhead for q in rows.values()),default=0)
        result['time_sensitivity'][str(overhead)]=dict(raster_elapsed_head_s=lower,horizontal_elapsed_head_s=upper,
                support_weight_per_raster_second=gain/lower if lower else None,
                support_weight_per_horizontal_second=gain/upper if upper else None)
    return result


def run(fixed,initial,stages,sample,receipt,new_count):
    tick=time.monotonic();prior,manifests=campaign(fixed,initial,stages)
    models={s['id']:s for s in compact.load(fixed)['stations']}
    prepared=prepared_details(prior)
    last=stages[-1];latest=json.loads((last/'result.json').read_bytes())
    require(digest(last/'plan.json')==latest['plan_sha256'],'Changed latest measured plan')
    last_plan=json.loads((last/'plan.json').read_bytes())
    persistent=sorted({r for w in last_plan['windows'][:len(latest['points'])] for r in w['distinct_deficient_anchors']})
    previous={}
    for root in stages:
        record=json.loads((root/'result.json').read_bytes());p=root/'plan.json'
        require(digest(p)==record['plan_sha256'],'Changed prior plan')
        previous.update({r['row']:False for r in json.loads(p.read_bytes()).get('diagnostics',[])})
    cells,sources,_=measured_patches(fixed,sample,receipt)
    candidates,unresolved=prefilter(cells,sources,models)
    fresh=pick_anchors(candidates,new_count,previous)
    require(not any(r['row'] in previous for r in fresh),'Expected distinct new measured spatial anchors')
    patch_count=len(cells);del cells,sources
    labels=['prior_target']*len(persistent)+['new_patch']*len(fresh)
    rows=[*persistent,*[r['row'] for r in fresh]]
    centers=compact.take_xyz(fixed,rows)
    prior_diag={r['row']:r for r in last_plan['diagnostics']}
    expected=[prior_diag[r]['anchor'] for r in persistent]+[r['anchor'] for r in fresh]
    np.testing.assert_array_equal(centers,np.asarray(expected,np.float32))
    catalogue={w:[] for w in WIDTHS};diagnostics=[]
    for start in range(0,len(rows),128):
        batch=centers[start:start+128]
        data=merge_prefiltered(batch,neighborhoods(fixed,batch),prepared)
        for i,(p,ids,incomplete) in enumerate(data):
            row=rows[start+i];anchor=batch[i];m=support(anchor,p,ids,incomplete,models)
            diagnostics.append(dict(row=row,anchor=anchor.tolist(),cohort=labels[start+i],**m))
            if m['status']!='measured planar support proxy' or m['max_nearest_m']<=.003 or (m['cross_head_offset_m'] or 0)>.003:
                continue
            for sid in np.unique(ids):
                if (ids==sid).sum()<5:
                    continue
                model=models[int(sid)];ray=anchor-np.asarray(model['xyz']);d=np.linalg.norm(ray)
                incidence=abs(ray@np.asarray(m['normal']))/d
                if incidence<.15:
                    continue
                quality=1/(1+d*PITCH/(.003*incidence))
                urgency=m['native_density_urgency']+max(0.,m['max_nearest_m']/.003-1)
                for width in WIDTHS:
                    window=rectangle(anchor,model,width)
                    if window is None:
                        continue
                    overlap=[r for _,r,_ in prior if r['id']==sid and not disjoint(r['window'],window)]
                    catalogue[width].append(dict(sid=int(sid),row=row,anchor=anchor.tolist(),window=window,window_cells=width**2,
                         metric=m,urgency=float(urgency),quality=float(quality),reobserve=bool(overlap),
                         previous_overlap_count=len(overlap)))
        print('Updated measured anchors',min(start+128,len(rows)),[len(catalogue[k]) for k in WIDTHS],flush=True)
    # Two exact 896^2 ray-budget units per arm. The three branch raw upper
    # bounds combined are <=38.54 MB. Firmware acceptance remains a separate
    # dependency. No GPU launch or retained data are performed by this planner.
    quotas={896:2,448:8,224:32}
    selected={k:select_windows(catalogue[k],quotas[k])[0] for k in WIDTHS}
    units=min(len(selected[k])//(896//k)**2 for k in WIDTHS)
    require(units>0,'No equal-ray supported conditional contrast')
    selected={k:v[:units*(896//k)**2] for k,v in selected.items()}
    summaries={k:branch_summary(v) for k,v in selected.items()}
    require(len({v['rays'] for v in summaries.values()})==1 and sum(v['worst_raw_bytes'] for v in summaries.values())<=50_000_000,
            'Conditional contrast budget mismatch')
    for k,summary in summaries.items():
        summary['angle_deg']=k*360/COLS
        summary['weight_per_million_rays']=summary['predicted_weight']*1e6/summary['rays']
    return dict(status='conditional CPU-only plan; firmware minimum and timing unverified',baseline_sha256=digest(fixed/'run.json'),
                campaign=manifests,prior_windows=len(prior),patch_count=patch_count,coarse_unresolved=unresolved,
                diagnostics={c:diagnostics_summary([r for r in diagnostics if r['cohort']==c]) for c in ('prior_target','new_patch')},
                all_diagnostics=diagnostics,branches=selected,branch_summary=summaries,
                native_grid=[COLS,ROWS],native_angular_step=2*np.pi/COLS,planning_wall_s=time.monotonic()-tick,
                qualification='No acquisition; same inferred native angular phase. Exact firmware minimum and seek overhead not verified. Timings provide model-only horizontal/raster sensitivities. Any actual data need separate approved guarded output and physical firmware validation.')


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('fixed','initial','sample','receipt','output'):
        p.add_argument(k,type=Path)
    p.add_argument('--prior-stage',action='append',type=Path,default=[])
    p.add_argument('--new-anchors',type=int,default=1536)
    a=p.parse_args();require(128<=a.new_anchors<=2048,'Bounded fresh patch cohort')
    save(a.output,run(a.fixed,a.initial,a.prior_stage,a.sample,a.receipt,a.new_anchors))
