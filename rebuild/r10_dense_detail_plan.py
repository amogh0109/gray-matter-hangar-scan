"""Measured-patch prefilter and native-rectangle ranking for bounded continuation."""
import argparse
import collections
import heapq
import json
import math
from pathlib import Path
import time

import numpy as np
from scipy.spatial import cKDTree

from . import r08_compact as compact
from .r08_capture import digest,require,save
from .r08_fixed import correct_pose,header
from .r09_density_probe import neighborhoods,support
from .r09_detail_campaign import campaign,merge_detail
from .r09_detail_campaign_refine import rectangle
from .r09_detail_plan import COLS,ROWS,WIDTH,PITCH,disjoint

CELL=.20
SMALL=895
SHIFT=np.array([40.,36.,0.])


def cell_keys(points):
    ij=np.floor((points+SHIFT)/CELL).astype(np.int64)
    return (ij[:,0]*10000+ij[:,1])*10000+ij[:,2]


def measured_patches(fixed,sample,receipt):
    """Scan every deterministic measured index row once, with bounded tiles."""
    meta=json.loads(receipt.read_bytes()); run=compact.load(fixed)
    require(meta['fixed_sha256']==digest(fixed/'run.json') and meta['sample_sha256']==digest(sample),
            'Changed measured stride index')
    n=meta['sample_count'];stride=meta['stride']
    require(n==(run['points']+stride-1)//stride,'Invalid measured stride')
    mm=np.memmap(sample,dtype='<f4',mode='r',offset=len(header(n)),shape=(n,3))
    cells={};sources={}
    for _,span in compact._spans(fixed,run):
        i0=(span['offset']+stride-1)//stride
        i1=(span['offset']+span['points']+stride-1)//stride
        sid=span['id']
        for start in range(i0,i1,150000):
            p=mm[start:min(i1,start+150000)].astype(float)
            keys,first,inv,count=np.unique(cell_keys(p),return_index=True,return_inverse=True,return_counts=True)
            xyz=[p[:,k] for k in range(3)]
            values=np.column_stack((count,*[np.bincount(inv,weights=x) for x in xyz],
                            *[np.bincount(inv,weights=xyz[i]*xyz[j]) for i,j in ((0,0),(0,1),(0,2),(1,1),(1,2),(2,2))]))
            for k,idx,v in zip(keys,first,values,strict=True):
                k=int(k);row=(start+int(idx))*stride
                if k not in cells:
                    cells[k]=v.copy()
                    sources[k]={}
                else:
                    cells[k]+=v
                entry=sources[k].get(sid)
                if entry is None:
                    sources[k][sid]=[v[:4].copy(),row,p[idx].copy()]
                else:
                    entry[0]+=v[:4]
        print('Enumerated',sid,'measured patches',len(cells),flush=True)
    del mm
    return cells,sources,run


def prefilter(cells,sources,models):
    """Estimate physical native pitch and observable patch quality, no ray labels."""
    candidates=[];unresolved=0
    for k,v in cells.items():
        n=v[0]
        if n<8:
            unresolved+=1;continue
        center=v[1:4]/n
        xx,xy,xz,yy,yz,zz=v[4:]/n
        cov=np.array([[xx,xy,xz],[xy,yy,yz],[xz,yz,zz]])-np.outer(center,center)
        eig,axes=np.linalg.eigh(cov)
        if eig[1]<1e-4 or eig[0]>.3*eig[1]:
            unresolved+=1;continue
        normal=axes[:,0]
        eyes=[];means=[];reps=[]
        for sid,(stats,row,p) in sources[k].items():
            if stats[0]<3:
                continue
            q=center-np.array(models[sid]['xyz']);d=np.linalg.norm(q)
            incidence=abs(q@normal)/max(d,1e-9)
            if incidence>.08:
                pitch=d*PITCH
                worst=.5*pitch*math.sqrt(1+1/incidence**2)
                eyes.append((worst,sid))
            means.append(float((stats[1:4]/stats[0]-center)@normal))
            reps.append((np.linalg.norm(p-center),row,p))
        if not eyes or not reps:
            unresolved+=1;continue
        worst,sid=min(eyes);cross=np.ptp(means) if len(means)>1 else 0.
        _,row,p=min(reps,key=lambda x:x[0])
        # Count density alone can be misleading at edges. The covariance spread
        # suppresses sliver patches; pitch and cross-view agreement are proxies.
        reliability=min(1.,eig[1]/.0008)
        predicted=max(0.,worst/.003-.55)+.3/max(1.,len(eyes))
        priority=reliability*(predicted+.25*min(2.,cross/.003))
        candidates.append(dict(key=int(k),row=int(row),anchor=p.tolist(),priority=float(priority),
                               normal=normal.tolist(),observed_sources=len(eyes),
                               best_lattice_radius_m=float(worst),cross_head_m=float(cross),
                               coarse_measured_rows=int(n)))
    return candidates,unresolved


def pick_anchors(candidates,count,previous=None):
    """Rank all patches then ensure spatial diversity before additional depth."""
    sorted_rows=sorted(candidates,key=lambda r:(-r['priority'],r['row']))
    previous=previous or {}
    fresh=[r for r in sorted_rows if r['row'] not in previous]
    revisit=[r for r in sorted_rows if previous.get(r['row'],False)]
    quota=count-min(count//4,len(revisit))
    chosen=[];used=set();macro=set()
    for r in fresh:
        coarse=tuple(np.floor((np.asarray(r['anchor'])+SHIFT)/.65).astype(int))
        if coarse not in macro:
            chosen.append(r);used.add(r['row']);macro.add(coarse)
        if len(chosen)>=quota//2:
            break
    for r in fresh:
        if len(chosen)>=quota:
            break
        if r['row'] not in used:
            chosen.append(r);used.add(r['row'])
    for r in [*revisit,*sorted_rows]:
        if len(chosen)>=count:
            break
        if r['row'] not in used:
            chosen.append(r);used.add(r['row'])
    return sorted(chosen,key=lambda r:r['key'])


def possible_centers(centers,eye,R,window):
    """Conservative vector prefilter of angular support, including near poles."""
    q=(centers-eye)@R
    d=np.linalg.norm(q,axis=1)
    a=np.arctan2(q[:,1],q[:,0])%(2*np.pi)
    e=np.arctan2(q[:,2],np.hypot(q[:,0],q[:,1]))
    cone=np.arcsin(np.minimum(1.,.028/np.maximum(d,1e-9)))
    half=np.arcsin(np.minimum(1.,np.sin(cone)/np.maximum(np.cos(e),1e-9)))
    c0,c1,r0,r1=window
    mid=(c0+c1)*.5*PITCH
    da=abs((a-mid+np.pi)%(2*np.pi)-np.pi)
    lower=math.radians(-55)+(r0+.5)*PITCH
    upper=math.radians(-55)+(r1-.5)*PITCH
    return ((d<=.028)|((da<=(c1-c0)*.5*PITCH+half+2*PITCH)&
                            (e>=lower-cone-2*PITCH)&(e<=upper+cone+2*PITCH)))


def prepared_details(observed):
    out=[]
    cache={}
    for root,row,nav in observed:
        key=str(nav)
        if key not in cache:
            with np.load(nav,allow_pickle=False) as z:
                cache[key]=correct_pose(z['origin'],z['rotation'],row['fit'])
        out.append(((root,row,nav),*cache[key]))
    return out


def merge_prefiltered(centers,data,prepared):
    for trip,eye,R in prepared:
        idx=np.flatnonzero(possible_centers(centers,eye,R,trip[1]['window']))
        if not len(idx):
            continue
        merged=merge_detail(centers[idx],[data[i] for i in idx],[trip])
        for i,value in zip(idx,merged,strict=True):
            data[i]=value
    return data


def select_windows(catalogue,count):
    """Measured anchor gain per actual native ray with nonoverlapping windows."""
    by_head=collections.defaultdict(list)
    for c in catalogue:
        by_head[c['sid']].append(c)
    for group in by_head.values():
        xy=np.array([[(r['window'][0]+r['window'][1])/2,(r['window'][2]+r['window'][3])/2] for r in group])
        tree=cKDTree(xy)
        for i,r in enumerate(group):
            width=r['window'][1]-r['window'][0]
            ids=tree.query_ball_point(xy[i],width/2,p=np.inf)
            r['support']={q['row']:q['urgency']*q['quality'] for q in (group[j] for j in ids)}
    chosen=[];used=set();selected_by_head=collections.defaultdict(list)
    for repeat in (False,True):
        heap=[(-sum(r['support'].values())/r['window_cells'],r['sid'],r['row'],i)
              for i,r in enumerate(catalogue) if r['reobserve']==repeat]
        heapq.heapify(heap)
        while len(chosen)<count and heap:
            old,sid,row,i=heapq.heappop(heap)
            best=catalogue[i]
            if any(not disjoint(w['window'],best['window']) for w in selected_by_head[sid]):
                continue
            new={k:v for k,v in best['support'].items() if k not in used}
            if not new:
                continue
            score=-sum(new.values())/best['window_cells']
            if score>old+1e-15:
                heapq.heappush(heap,(score,sid,row,i))
                continue
            used.update(new)
            selected={**{k:v for k,v in best.items() if k!='support'},
                      'priority_gain':sum(new.values()),'distinct_deficient_anchors':list(new)}
            chosen.append(selected);selected_by_head[sid].append(selected)
    return chosen,used


def run(fixed,initial,stages,sample,receipt,count,anchor_count,small_only=False,diversify=False):
    tick=time.monotonic()
    prior,manifests=campaign(fixed,initial,stages);prep=prepared_details(prior)
    cells,sources,run=measured_patches(fixed,sample,receipt)
    models={s['id']:s for s in run['stations']}
    candidates,unresolved=prefilter(cells,sources,models)
    previous={}
    if diversify:
        for root in stages:
            record=json.loads((root/'result.json').read_bytes())
            path=root/'plan.json'
            require(digest(path)==record['plan_sha256'],'Changed prior measured anchor plan')
            plan=json.loads(path.read_bytes())
            for r in plan.get('diagnostics',[]):
                previous[r['row']]=(r['status']=='measured planar support proxy' and
                                    r.get('max_nearest_m',0)>.003 and (r.get('cross_head_offset_m') or 0)<=.003)
    selected=pick_anchors(candidates,anchor_count,previous)
    rows=[r['row'] for r in selected];centers=compact.take_xyz(fixed,rows)
    np.testing.assert_array_equal(centers,np.asarray([r['anchor'] for r in selected],np.float32))
    patch_count=len(cells);del cells,sources
    catalogue=[];diagnostics=[]
    for start in range(0,len(rows),128):
        batch=centers[start:start+128]
        data=merge_prefiltered(batch,neighborhoods(fixed,batch),prep)
        for i,(p,head_ids,incomplete) in enumerate(data):
            anchor=batch[i];r=selected[start+i];row=r['row']
            m=support(anchor,p,head_ids,incomplete,models)
            diagnostics.append(dict(row=row,anchor=anchor.tolist(),coarse_priority=r['priority'],**m))
            if m['status']!='measured planar support proxy' or m['max_nearest_m']<=.003 or (m['cross_head_offset_m'] or 0)>.003:
                continue
            for sid in np.unique(head_ids):
                if (head_ids==sid).sum()<5:
                    continue
                model=models[int(sid)];ray=anchor-np.array(model['xyz']);d=np.linalg.norm(ray)
                cos=abs(ray@np.array(m['normal']))/d
                if cos<.15:
                    continue
                quality=1/(1+d*PITCH/(.003*cos))
                urgency=m['native_density_urgency']+max(0.,m['max_nearest_m']/.003-1)
                # Larger windows may add more neighboring deficient anchors;
                # both full-pitch aperture profiles compete on per-ray cost.
                for width in ((SMALL,) if small_only else (SMALL,WIDTH)):
                    w=rectangle(anchor,model,width)
                    if w is None:
                        continue
                    overlap=[q for _,q,_ in prior if q['id']==sid and not disjoint(q['window'],w)]
                    catalogue.append(dict(sid=int(sid),row=row,anchor=anchor.tolist(),window=w,window_cells=width**2,
                        metric=m,quality=float(quality),urgency=float(urgency),reobserve=bool(overlap),
                        previous_overlap_count=len(overlap)))
        print('Native confirmed anchors',min(start+128,len(rows)),'window candidates',len(catalogue),flush=True)
    windows,used=select_windows(catalogue,count)
    require(windows,'No supported measured deficient native windows')
    return dict(baseline_sha256=digest(fixed/'run.json'),campaign=manifests,native_grid=[COLS,ROWS],
                window_width=WIDTH,window_cells=WIDTH**2,window_profiles=[SMALL] if small_only else [SMALL,WIDTH],windows=windows,
                window_cells_total=sum(w['window_cells'] for w in windows),anchors=len(rows),
                measured_patch_count=patch_count,patches_with_prefilter=len(candidates),unresolved_patches=unresolved,
                prefilter='All measured stride rows binned in 0.2m cells; physical native angular pitch, local PCA, head support and uncertainty; stratified native confirmation.',
                catalogue_count=len(catalogue),unique_deficient_anchors=len(used),reobserved_windows=sum(w['reobserve'] for w in windows),
                previously_probed_anchors=sum(r in previous for r in rows),new_spatial_anchors=sum(r not in previous for r in rows),
                diagnostics=diagnostics,planning_wall_s=time.monotonic()-tick)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('fixed','initial','sample','receipt','output'):
        p.add_argument(k,type=Path)
    p.add_argument('--prior-stage',action='append',type=Path,default=[])
    p.add_argument('--windows',type=int,default=96)
    p.add_argument('--anchors',type=int,default=4096)
    p.add_argument('--small-only',action='store_true')
    p.add_argument('--diversify',action='store_true')
    a=p.parse_args();require(1<=a.windows<=(384 if a.small_only else 96) and 128<=a.anchors<=8192,'Bounded planning budget')
    result=run(a.fixed,a.initial,a.prior_stage,a.sample,a.receipt,a.windows,a.anchors,a.small_only,a.diversify)
    save(a.output,result);print(len(result['windows']),result['window_cells_total'],flush=True)
