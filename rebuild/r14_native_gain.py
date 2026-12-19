"""Measured tangent-gap and native phase ranking, R14 bounded experiments."""
import argparse
import collections
import json
import math
from pathlib import Path
import time
import numpy as np
from scipy.spatial import ConvexHull,cKDTree
from scipy.stats import ncx2

from .r08_capture import digest,require,save
from .r10_evidence import take_xyz
from .r10_detail import neighborhoods
from .r09_detail_plan import COLS,ROWS,PITCH,WIDTH,disjoint
from .r09_detail_campaign_refine import rectangle
from .r09_density_probe import support
from .r10_dense_detail_plan import select_windows,SMALL
from .r08_optical import slopes,NEAR,FAR
from .r09_store import measured


def anchors(manifest,mission,count):
    """Mix physically sparse mission patches and prior measured deficient cells."""
    if isinstance(mission,(str,Path)):
        with np.load(mission,allow_pickle=False) as z:
            return anchors(manifest,{k:z[k] for k in ('xyz','rows','sources','normals','spacing_m','views')},count)
    z=mission
    xyz=z['xyz'];rows=z['rows'];source=z['sources'];normal=z['normals'];spacing=z['spacing_m'];views=z['views']
    best=np.full(len(xyz),np.inf)
    for model in manifest['stations']:
        sid=model['id'];ray=xyz-np.asarray(model['xyz']);d=np.linalg.norm(ray,axis=1)
        cos=abs(np.einsum('ij,ij->i',ray,normal))/np.maximum(d,1e-9)
        pitch=.5*d*PITCH*np.sqrt(1+1/np.maximum(cos,.08)**2)
        supported=(source&(1<<(sid-1)))!=0
        best=np.minimum(best,np.where(supported,pitch,np.inf))
    priority=np.maximum(0,best/.003-.6)+np.minimum(3,spacing/.003)*.35+.2/np.maximum(views,1)
    priority[(np.linalg.norm(normal,axis=1)<.9)|~np.isfinite(priority)|~np.isfinite(best)]=-np.inf
    order=np.argsort(-priority,kind='stable');picked=[];used=set()
    def add(row,point,origin):
        key=tuple(np.floor(np.asarray(point)/.20).astype(int))
        if key in used or any(np.linalg.norm(np.asarray(point)-x['anchor'])<.06 for x in picked):return
        used.add(key);picked.append(dict(row=int(row),anchor=np.asarray(point,dtype=np.float32).tolist(),origin=origin))
    for i in order:
        if not np.isfinite(priority[i]):break
        add(rows[i],xyz[i],'physical pitch prefilter')
        if len(picked)>=count//2:break
    prior=[]
    for d in manifest['details']:
        root=Path(d['root']);receipt=json.loads((root/'result.json').read_bytes());path=root/'plan.json'
        require(digest(root/'result.json')==d['result_sha256'] and digest(path)==receipt['plan_sha256'],'Changed measured plan')
        prior.extend(r for r in json.loads(path.read_bytes())['diagnostics'] if r['status']=='measured planar support proxy' and r['max_nearest_m']>.003)
    prior.sort(key=lambda r:(-r.get('q90_nearest_m',0),-r.get('max_nearest_m',0),r['row']))
    for r in prior:
        add(r['row'],r['anchor'],'persistent measured tail')
        if len(picked)>=count:break
    for i in order:
        if len(picked)>=count or not np.isfinite(priority[i]):break
        add(rows[i],xyz[i],'physical pitch prefilter')
    center=take_xyz(manifest,[r['row'] for r in picked])
    np.testing.assert_array_equal(center,np.asarray([r['anchor'] for r in picked],np.float32))
    return picked,center


def wrist_neighbors(jobs,centers,radius=.027,*,manifest=None):
    """Read actual accepted native depth only near selected physical anchors."""
    result=[[] for _ in centers];frames=0;table=slopes();lo=table.min(0);hi=table.max(0)
    for job in jobs:
        root=job/'motion';fusion=json.loads((root/'fusion.json').read_bytes())
        if manifest is not None:
            recorded=json.loads((Path(fusion['fixed_reference'])/'run.json').read_bytes())
            require(recorded==manifest,'Wrist support belongs to a different fixed measurement manifest')
        for i,r in enumerate(fusion['frames']):
            if not r['accepted']:continue
            T=np.array(r['estimated_world_T_camera']);local=(centers-T[:3,3])@T[:3,:3];z=local[:,2]
            uv=local[:,:2]/np.maximum(z[:,None],1e-9)
            possible=np.flatnonzero((z>NEAR-radius)&(z<FAR+radius)&
                      ((uv>=lo-.08)&(uv<=hi+.08)).all(1))
            if not len(possible):continue
            depth,ids=measured(root,i,r);frames+=1
            tree=cKDTree(local[possible]);low=local[possible].min(0)-radius;high=local[possible].max(0)+radius
            for k in range(0,len(ids),250000):
                pixel=ids[k:k+250000];z=depth.ravel()[pixel]
                x=np.column_stack((table[pixel]*z[:,None],z))
                x=x[((x>=low)&(x<=high)).all(1)]
                if not len(x):continue
                distance,owner=tree.query(x,distance_upper_bound=radius)
                valid=np.isfinite(distance);x=x[valid];owner=owner[valid]
                for j in np.unique(owner):result[possible[j]].append((x[owner==j]@T[:3,:3].T+T[:3,3]).astype(np.float32))
        print('Wrist native subset verified',job.name,frames,flush=True)
    return [np.concatenate(v) if v else np.empty((0,3),np.float32) for v in result],frames


def measured_holes(center,fixed,heads,wrist,incomplete):
    if incomplete or len(fixed)<20:return None
    p=fixed-center;_,axes=np.linalg.eigh(np.cov(p.T));height=p@axes[:,0]
    good=abs(height-np.median(height))<.006;p=p[good];heads=heads[good]
    if len(p)<20:return None
    eig,axes=np.linalg.eigh(np.cov(p.T))
    if eig[1]<2e-6 or eig[0]>.12*eig[1]:return None
    normal=axes[:,0];h=p@normal;offset=np.median(h);tangent=p@axes[:,1:]
    try:hull=ConvexHull(tangent)
    except Exception:return None
    grid=np.mgrid[-.016:.0161:.002,-.016:.0161:.002].reshape(2,-1).T
    grid=grid[np.linalg.norm(grid,axis=1)<=.016]
    grid=grid[(grid@hull.equations[:,:2].T+hull.equations[:,2]<-.003).all(1)]
    if len(grid)<20:return None
    query=center+np.column_stack((np.full(len(grid),offset),grid))@axes.T
    fixed_d=cKDTree(fixed).query(query)[0]
    combined=fixed_d if not len(wrist) else np.minimum(fixed_d,cKDTree(wrist).query(query)[0])
    hole=combined>.003
    real_heads=[]
    for sid in np.unique(heads):
        q=h[heads==sid]
        if len(q)>=5 and abs(np.median(q)-offset)<=.003:real_heads.append(int(sid))
    return dict(query=query[hole],normal=normal,plane=center+offset*normal,eligible_heads=real_heads,
                probes=len(query),fixed_holes=int((fixed_d>.003).sum()),combined_holes=int(hole.sum()),
                q90_nearest_m=float(np.quantile(combined,.9)),max_nearest_m=float(combined.max()),
                normal_residual_m=float(np.median(abs(h-offset))))


def native_probability(query,plane,normal,model):
    """Nominal lattice + documented noise proximity proxy; planning queries only."""
    if not len(query):return np.empty(0)
    eye=np.asarray(model['xyz']);R=np.asarray(model['rotation']);rel=(query-eye)@R
    a=np.arctan2(rel[:,1],rel[:,0])%(2*np.pi);e=np.arctan2(rel[:,2],np.hypot(rel[:,0],rel[:,1]))
    c=np.rint(a/PITCH).astype(int)%COLS
    r=np.rint((e-math.radians(-55))/PITCH-.5).astype(int)
    nohit=np.ones(len(query));distance=np.linalg.norm(query-eye,axis=1)
    incidence=abs((query-eye)@normal)/np.maximum(distance,1e-9)
    # Isotropic upper scatter proxy reflects grazing angular projection; actual
    # P40 noise is anisotropic and aperture/phase remains engineering-inferred.
    sigma=np.hypot(distance*np.deg2rad(8/3600)/np.maximum(incidence,.15),.0005)
    for dc in (-1,0,1):
        for dr in (-1,0,1):
            az=(c+dc)%COLS*PITCH;row=r+dr;el=math.radians(-55)+(row+.5)*PITCH
            u=np.column_stack((np.cos(az)*np.cos(el),np.sin(az)*np.cos(el),np.sin(el)))@R.T
            cos=u@normal;t=np.divide((plane-eye)@normal,cos,out=np.full(len(query),np.nan),where=abs(cos)>.10)
            nominal=eye+t[:,None]*u;dist=np.linalg.norm(nominal-query,axis=1)
            p=ncx2.cdf((.003/sigma)**2,3,(dist/sigma)**2)
            p=np.where((row>=0)&(row<ROWS)&(t>=.4)&(t<=120.)&np.isfinite(p),p*.98,0.)
            nohit*=1-p
    return 1-nohit


def choose(catalogue,count):
    """Distinct measured hole-support opportunity per physical elapsed time."""
    grouped=collections.defaultdict(list)
    for c in catalogue:grouped[c['sid']].append(c)
    for sid,group in grouped.items():
        centers=np.array([[(c['window'][0]+c['window'][1])*.5,(c['window'][2]+c['window'][3])*.5] for c in group]);tree=cKDTree(centers)
        for i,c in enumerate(group):
            width=c['window'][1]-c['window'][0]
            ids=tree.query_ball_point(centers[i],width*.5,p=np.inf)
            c['gain']={group[j]['row']:group[j]['expected_hole_support'] for j in ids}
    chosen=[];used=set();head_time=collections.defaultdict(float)
    for fresh in (True,False):
        while len(chosen)<count:
            options=[]
            for c in catalogue:
                if fresh==c['reobserve']:continue
                if any(v['sid']==c['sid'] and not disjoint(v['window'],c['window']) for v in chosen):continue
                add={k:v for k,v in c['gain'].items() if k not in used}
                if not add:continue
                gain=sum(add.values());dt=3246*(c['window'][1]-c['window'][0])/COLS+20
                head=c['sid'];prior=head_time[head];new=prior+dt+(58 if prior==0 else 0)
                old_max=max(head_time.values(),default=0);elapsed=max(old_max,new)-old_max
                score=gain/(max(1.,elapsed)+.20*dt)
                options.append((score,gain,-head,-c['row'],c,add,new))
            if not options:break
            _,gain,_,_,c,add,new=max(options,key=lambda r:r[:4]);used.update(add);head_time[c['sid']]=new
            chosen.append({**{k:v for k,v in c.items() if k!='gain'},'priority_gain':gain,'distinct_deficient_anchors':list(add)})
    return chosen,used


def plan(manifest,patches,count=384,window_count=32,*,jobs=()):
    """Fresh runner passes its measured patch arrays; no assessment inputs."""
    start=time.monotonic();picked,centers=anchors(manifest,patches,count)
    wrist,frames=wrist_neighbors(jobs,centers,manifest=manifest);models={r['id']:r for r in manifest['stations']};catalogue=[];diagnostics=[]
    prior=collections.defaultdict(list)
    for s in manifest['spans']:
        if s['kind']=='window':prior[s['id']].append(s['window'])
    for i in range(0,len(centers),128):
        batch=centers[i:i+128];actual=neighborhoods(manifest,batch)
        for j,(p,h,inc) in enumerate(actual):
            anchor=batch[j];row=picked[i+j];local=measured_holes(anchor,p,h,wrist[i+j],inc)
            if local is None:
                diagnostics.append(dict(**row,status='unresolved measured patch',wrist_points=len(wrist[i+j])));continue
            metric={k:v for k,v in local.items() if k not in ('query','normal','plane','eligible_heads')}
            diagnostics.append(dict(**row,status='measured tangent support',wrist_points=len(wrist[i+j]),
                                    normal=local['normal'].tolist(),eligible_heads=local['eligible_heads'],**metric))
            if not len(local['query']):continue
            old=support(anchor,p,h,inc,models)
            for sid in local['eligible_heads']:
                model=models[sid];prob=native_probability(local['query'],local['plane'],local['normal'],model)
                gain=float(np.sum(prob));v=anchor-np.asarray(model['xyz']);d=np.linalg.norm(v);cos=abs(v@local['normal'])/d
                if gain<=.05 or cos<.15:continue
                quality=1/(1+d*PITCH/(.003*cos));urgency=float(old.get('native_density_urgency',0)+max(0,old.get('max_nearest_m',0)/.003-1))
                for width in (SMALL,WIDTH):
                    w=rectangle(anchor,model,width)
                    if w is None:continue
                    overlap=sum(not disjoint(q,w) for q in prior[sid])
                    catalogue.append(dict(sid=sid,row=row['row'],anchor=anchor.tolist(),window=w,window_cells=width**2,
                        metric={**old,'max_nearest_m':local['max_nearest_m'],
                                'r14_measured_combined_holes':local['combined_holes']},quality=quality,urgency=urgency,
                        expected_hole_support=gain,reobserve=bool(overlap),previous_overlap_count=overlap))
        print('Exact native measured centers',min(i+128,len(centers)),'candidate choices',len(catalogue),flush=True)
    old,_=select_windows([dict(c) for c in catalogue],window_count)
    new,used=choose([dict(c) for c in catalogue],window_count)
    def summary(windows):
        # Evaluate distinct anchor opportunities under the same measured
        # phase proxy, without any independent evaluator.
        candidates={(c['sid'],c['row']):c['expected_hole_support'] for c in catalogue}
        gains={};times=collections.defaultdict(float)
        for w in windows:
            for row in w['distinct_deficient_anchors']:
                gains[row]=max(gains.get(row,0),candidates.get((w['sid'],row),0))
            times[w['sid']]+=3246*(w['window'][1]-w['window'][0])/COLS+20
        return dict(windows=len(windows),rays=sum(w['window_cells'] for w in windows),distinct_anchors=len(gains),
                    predicted_hole_support=sum(gains.values()),horizontal_head_max_s=max((v+58 for v in times.values()),default=0))
    plan=dict(grid=[COLS,ROWS],windows=new,diagnostics=diagnostics,anchors=len(picked),candidate_count=len(catalogue),
              unique_deficient_anchors=len(used),logical_window_limit=window_count,window_profiles=[SMALL,WIDTH],
              planning='Measured fixed and wrist tangent holes, native phase proximity proxy, physical head elapsed time',
              wrist_fusion_sha256=[digest(j/'motion/fusion.json') for j in jobs],wrist_frames_read=frames,
              old_predicted=summary(old),new_predicted=summary(new),wall_s=time.monotonic()-start,
              qualification='Hypothetical measured-support probes only. No truth/evaluator, no generated cloud or guaranteed coverage.')
    return plan


def run(fixed,jobs,output,count=384,window_count=32):
    result=plan(json.loads((fixed/'run.json').read_bytes()),fixed/'mission.npz',count,window_count,jobs=jobs)
    result.update(source_sha256=digest(fixed/'run.json'),mission_sha256=digest(fixed/'mission.npz'))
    save(output,result);print(json.dumps({k:result[k] for k in ('old_predicted','new_predicted','wall_s')}),flush=True)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('fixed',type=Path);p.add_argument('output',type=Path);p.add_argument('jobs',type=Path,nargs='*')
    p.add_argument('--anchors',type=int,default=384);p.add_argument('--windows',type=int,default=32)
    a=p.parse_args();require(128<=a.anchors<=1024 and 1<=a.windows<=96,'Bounded R14 experiment');run(a.fixed,a.jobs,a.output,a.anchors,a.windows)
