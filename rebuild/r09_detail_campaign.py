"""Multi-stage measured-only adaptive window planner, with immutable prior evidence."""
import argparse
import json
import math
from pathlib import Path
import time
from types import SimpleNamespace
import numpy as np
from . import native,r08_compact as compact
from .r08_capture import digest,require,save
from .r08_fixed import correct_pose,transform
from .r09_density_probe import neighborhoods,support,intervals,bounds
from .r09_detail_plan import window,disjoint,COLS,ROWS,WIDTH,PITCH
from .r09_detail_stage import stratified


def campaign(fixed,initial,stages):
    """Verify old receipts and resolve each native calibration evidence path."""
    baseline=digest(fixed/'run.json')
    result=[]
    manifests=[]
    first=None
    for root in [initial,*stages]:
        record=json.loads((root/'result.json').read_bytes())
        h=digest(root/'result.json')
        require(record['baseline_sha256']==baseline and record['engine']=='mujoco_warp.rays',
                'Changed campaign baseline or engine')
        if first:
            require(record['prior_sha256']==first,'Stage not tied to first adaptive experiment')
            # New campaign stages additionally list all earlier immutable receipts.
            if 'campaign_sha256' in record:
                require(record['campaign_sha256']==[m['sha256'] for m in manifests],'Incomplete campaign chain')
        else:
            first=h
        for name,sha in record['sha256'].items():
            require(digest(root/name)==sha,'Changed campaign input')
        for row in record['points']:
            if root==initial and row['branch']!='target':
                continue
            if row.get('calibration_source')=='prior':
                nav=initial/row['evidence']
            elif row.get('calibration_source')=='campaign':
                nav=Path(row['calibration_root'])/row['evidence']
            else:
                nav=root/row['evidence']
            require(digest(nav)==row['fit']['measurement_sha256'],'Changed campaign calibration')
            result.append((root,row,nav))
        manifests.append(dict(path=str(root.resolve()),sha256=h,source_sha256=record['source_sha256']))
    require(len({m['source_sha256'] for m in manifests})==1,'Mixed test objects')
    return result,manifests


def merge_detail(centers,data,observed):
    """Add only actual retained prior adaptive returns near each measured anchor."""
    for root,row,nav in observed:
        with np.load(nav,allow_pickle=False) as z:
            a,e=z['full_azimuth'],z['full_elevation']
            pose=SimpleNamespace(origin=z['origin'],rotation=z['rotation'])
        eye,R=correct_pose(pose.origin,pose.rotation,row['fit'])
        tables=np.cos(a),np.sin(a),np.cos(e),np.sin(e)
        wc0,wc1,wr0,wr1=row['window']
        groups=[]
        owners=[]
        for i,center in enumerate(centers):
            q=intervals(center,eye,R,a,e,.027)
            if q is None or not len(q):
                continue
            # Intersect with this actual acquired rectangle before raw lookup.
            col=q[:,0]//ROWS
            pick=(col>=wc0)&(col<wc1)
            q=q[pick]
            col=col[pick]
            if not len(q):
                continue
            q[:,0]=np.maximum(q[:,0],col*ROWS+wr0)
            q[:,1]=np.minimum(q[:,1],col*ROWS+wr1)
            q=q[q[:,1]>q[:,0]]
            if len(q):
                groups.append(q)
                owners.extend([i]*len(q))
        if not groups or row['points']==0:
            continue
        mm=np.memmap(root/row['raw'],mode='r',dtype=native.EVIDENCE)
        which=np.array(owners)
        ix=bounds(mm['ray_index'],np.concatenate(groups))
        for j in np.unique(which):
            records=[mm[l:h].copy() for l,h in ix[which==j] if h>l]
            if not records:
                continue
            rec=np.concatenate(records)
            xyz=transform(native.project(tables,rec['ray_index'],rec['range_m'],pose),row['fit'])
            xyz=xyz[np.linalg.norm(xyz-centers[j],axis=1)<=.027]
            p,s,incomplete=data[j]
            data[j]=(np.concatenate((p,xyz)),np.r_[s,np.full(len(xyz),row['id'],np.int32)],incomplete)
        del mm
    return data


def pick_windows(catalogue,count):
    """Prefer fresh windows, then reobserve only still-deficient measured supports."""
    for c in catalogue:
        others=[p for p in catalogue if p['sid']==c['sid'] and
                abs(p['window'][0]-c['window'][0])<WIDTH//2 and
                abs(p['window'][2]-c['window'][2])<WIDTH//2]
        c['support']={int(p['row']):p['urgency']*p['quality'] for p in others}
    used=set()
    chosen=[]
    for repeats in (False,True):
        while len(chosen)<count:
            valid=[c for c in catalogue if c['reobserve']==repeats and
                   all(p['sid']!=c['sid'] or disjoint(p['window'],c['window']) for p in chosen)]
            if not valid:
                break
            best=max(valid,key=lambda c:(sum(v for r,v in c['support'].items() if r not in used),
                                         -c['sid'],-c['row']))
            gain={r:v for r,v in best['support'].items() if r not in used}
            if not gain:
                break
            used.update(gain)
            chosen.append({**{k:v for k,v in best.items() if k!='support'},
                           'priority_gain':sum(gain.values()),'distinct_deficient_anchors':list(gain)})
    return chosen,len(used)


def plan(fixed,initial,stages,sample,receipt,count,anchor_count):
    start=time.monotonic()
    report=compact.load(fixed)
    measured,manifests=campaign(fixed,initial,stages)
    rows,centers,cell_count=stratified(fixed,sample,receipt,anchor_count)
    stations={s['id']:s for s in report['stations']}
    windows=[]
    diagnostics=[]
    for begin in range(0,len(centers),128):
        batch=centers[begin:begin+128]
        data=merge_detail(batch,neighborhoods(fixed,batch),measured)
        for i,(points,heads,incomplete) in enumerate(data):
            center=batch[i]
            row=int(rows[begin+i])
            metric=support(center,points,heads,incomplete,stations)
            diagnostics.append(dict(row=row,anchor=center.tolist(),**metric))
            if (metric['status']!='measured planar support proxy' or metric['max_nearest_m']<=.003
                    or (metric['cross_head_offset_m'] or 0)>.003):
                continue
            for sid in np.unique(heads):
                if np.sum(heads==sid)<5:
                    continue
                head=stations[int(sid)]
                w=window(center,head)
                if w is None:
                    continue
                ray=center-np.asarray(head['xyz'])
                d=float(np.linalg.norm(ray))
                cosine=abs(ray@np.asarray(metric['normal']))/d
                if cosine<.15:
                    continue
                overlap=[r for _,r,_ in measured if r['id']==sid and not disjoint(r['window'],w)]
                quality=1/(1+d*PITCH/(.003*cosine))
                urgency=metric['native_density_urgency']+max(0.,metric['max_nearest_m']/.003-1)
                windows.append(dict(sid=int(sid),row=row,anchor=center.tolist(),window=w,metric=metric,
                    quality=float(quality),urgency=float(urgency),reobserve=bool(overlap),
                    previous_overlap_count=len(overlap)))
        print('Measured anchors',min(begin+128,len(centers)),'candidate windows',len(windows),flush=True)
    chosen,used=pick_windows(windows,count)
    require(len(chosen)>0,'No measured deficient windows remain in catalogue')
    return dict(baseline_sha256=digest(fixed/'run.json'),campaign=manifests,
        native_grid=[COLS,ROWS],window_width=WIDTH,window_cells=WIDTH**2,
        windows=chosen,occupied_measured_cells=cell_count,anchors=len(rows),
        catalogue_count=len(windows),unique_deficient_anchors=used,
        reobserved_windows=sum(w['reobserve'] for w in chosen),
        diagnostics=diagnostics,planning_wall_s=time.monotonic()-start)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('fixed','initial','sample','receipt','output'):
        p.add_argument(name,type=Path)
    p.add_argument('--prior-stage',action='append',type=Path,default=[])
    p.add_argument('--windows',type=int,default=96)
    p.add_argument('--anchors',type=int,default=4096)
    a=p.parse_args()
    require(1<=a.windows<=96 and 128<=a.anchors<=8192,'Campaign CPU/GPU budget')
    result=plan(a.fixed,a.initial,a.prior_stage,a.sample,a.receipt,a.windows,a.anchors)
    save(a.output,result)
    print('Frozen distinct windows',len(result['windows']),'reobservations',result['reobserved_windows'],flush=True)
