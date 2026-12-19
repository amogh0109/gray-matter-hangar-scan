"""Sparse odometric pose graph for live close and isolated measurement replay.

No physics, meshes, simulator telemetry, score lookup or pose truth.
"""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from scipy.spatial import cKDTree
from scipy.optimize import minimize
from scipy.sparse import coo_matrix,diags
from scipy.sparse.linalg import spsolve

from .mobile_scan_registration import deproject,world
from .mobile_scan_continuity import motion

VERSION='se2-support-v1'
MAX_VIEWS=160  # SLSQP uses a dense constraint Jacobian on 3 * frame count variables.


def eligible(frames,pixels):
    return len(frames)<=MAX_VIEWS and sum(bool(len(p)) for p in pixels)>=18


def build_groups(path,n,offset,expected,cap=2_000_000):
    """Hash the entire fixed input and form disjoint bounded search trees."""
    digest=hashlib.sha256()
    rng=np.random.default_rng(157)
    prior=np.random.default_rng(37)
    chunks=[]
    size=0
    def compact():
        xyz,r,valid=(np.concatenate(seq) for seq in zip(*chunks))
        if len(r)>cap:
            ids=np.argpartition(r,cap-1)[:cap]
            xyz,r,valid=xyz[ids],r[ids],valid[ids]
        return xyz,r,valid
    with path.open('rb') as f:
        digest.update(f.read(offset))
        for i in range(0,n,250000):
            count=min(n-i,250000)
            xyz=np.fromfile(f,'<f4',count*3).reshape(count,3)
            digest.update(xyz)
            ids=np.flatnonzero(xyz[:,2]<2.4)
            r=rng.random(len(ids))
            pick=r<.04
            independent=prior.random(len(ids))[pick]>=.05
            chunks.append((xyz[ids[pick]],r[pick],independent))
            size+=len(independent)
            if size>cap+250000:
                chunks=[compact()]
                size=cap
        require(not f.read(1) and digest.hexdigest()==expected,'Fixed scan changed during acquisition')
    if not chunks:
        return (np.empty((0,3),dtype='<f4'),)*3
    xyz,_,flags=compact()
    order=np.arange(len(xyz))
    rng.shuffle(order)
    return partition(xyz[order],flags[order])


def sha(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()


def require(ok,message):
    if not ok:
        raise ValueError(message)


def index(source,out):
    """Read and hash every fixed point. Select only measured XYZ as search anchors."""
    out.mkdir(exist_ok=False,parents=True)
    data=json.loads((source/'fusion.json').read_text(encoding='utf8'))
    digest=hashlib.sha256()
    n=data['fixed_points']
    rng=np.random.default_rng(157)
    chosen=[]
    total=0
    with (source/'scan.ply').open('rb') as f:
        for _ in range(64):
            line=f.readline(4096)
            digest.update(line)
            if line.strip()==b'end_header':
                break
        require(line.strip()==b'end_header','Missing PLY header')
        for i in range(0,n,250000):
            p=np.fromfile(f,'<f4',3*min(n-i,250000)).reshape(-1,3)
            digest.update(p)
            require(np.isfinite(p).all(),'Corrupt fixed input')
            ids=np.flatnonzero(p[:,2]<2.4)
            total+=len(ids)
            pick=ids[rng.random(len(ids))<.04]
            if len(pick):
                chosen.append(p[pick])
        require(not f.read(1),'Unexpected data after fixed vertices')
    name=digest.hexdigest()
    require(name==data['sha256']['scan.ply'],'Invalid source cloud')
    selected=np.concatenate(chosen)
    rng.shuffle(selected)
    path=out/'index.npy'
    np.save(path,selected,allow_pickle=False)
    info=dict(fixed_sha256=name,index_sha256=sha(path),lower_candidates=total,
              selected=len(selected),source=source.name)
    (out/'measurement-index.json').write_text(json.dumps(info,indent=2))
    print(info,flush=True)


def dataset(source,out):
    meta=json.loads((out/'measurement-index.json').read_text())
    require(meta['source']==source.name and sha(out/'index.npy')==meta['index_sha256'],'Wrong index')
    data=json.loads((source/'fusion.json').read_text(encoding='utf8'))
    require(meta['fixed_sha256']==data['sha256']['scan.ply'],'Changed fixed input')
    require(sha(source/'mobile_evidence.npz')==data['sha256']['mobile_evidence.npz'],'Changed evidence')
    with np.load(source/'mobile_evidence.npz',allow_pickle=False) as ev:
        p,z=ev['pixel'],ev['depth_mm']
    frames=data['frames']
    odom=np.array([f['odometry'] for f in frames])
    times=np.array([f['t'] for f in frames])
    local=[]
    for f in frames:
        s=f['start']
        q=deproject(p[s:s+f['added']],z[s:s+f['added']])
        local.append(q)
    return data,odom,times,local


def split(out):
    """Withhold measured fixed points outside the live priority reservoir too."""
    meta=json.loads((out/'measurement-index.json').read_text())
    points=np.load(out/'index.npy',allow_pickle=False)
    live=np.random.default_rng(37)
    replay=np.random.default_rng(157)
    flags=[]
    low=0
    for i in range(0,meta['lower_candidates'],250000):
        n=min(meta['lower_candidates']-i,250000)
        k=live.random(n)
        low+=int(np.count_nonzero(k<.05))
        flags.append(k[replay.random(n)<.04]>=.05)
    require(low>1_000_000,'Not enough disjoint fixed measurements')
    independent=np.concatenate(flags)
    replay.shuffle(independent)
    require(len(independent)==len(points),'Changed priority ordering')
    return partition(points,independent)


def partition(points,independent):
    fold=np.arange(len(points))%5
    fit=fold>=2
    gate=(fold==0)&independent
    test=(fold==1)&independent
    return points[fit],points[gate],points[test]


def sparse_links(q,odom,t):
    factors,sigma=motion(odom,t)
    n=len(q)
    r=factors(q-odom)
    delta=np.diff(q[:,:2],axis=0)-r[:,:2]
    m=3*(n-1)
    ix=np.arange(m)
    shift=np.arange(0,m,3)
    row=np.r_[ix,ix,shift,shift+1]
    col=np.r_[ix,ix+3,shift+2,shift+2]
    coeff=np.r_[-np.ones(m),np.ones(m),delta[:,1],-delta[:,0]]
    a=coo_matrix((coeff/sigma.ravel()[row],(row,col)),shape=(m,3*n)).tocsr()
    b=(r/sigma).ravel()
    return a,b


def constrained(q,odom,t,h):
    """Closest trajectory in the geometric normal metric satisfying all prior bounds."""
    n=len(q)
    scale=np.tile([.25,.25,.055],n)
    metric=diags(scale)@h@diags(scale)
    metric=metric/np.mean(metric.diagonal())
    goal=(q-odom).ravel()/scale
    def cost(x):
        d=x-goal
        g=metric@d
        return .5*(d@g),g
    # 0.1% margin protects strict inequalities under optimizer tolerances.
    def constraint(x,derivative=False):
        a,r=sparse_links(odom+(scale*x).reshape(n,3),odom,t)
        z=np.r_[x,r/3].reshape(-1,3)
        if derivative:
            jac=np.vstack((np.eye(3*n),a.toarray()*scale/3)).reshape(-1,3,3*n)
            return np.vstack((-2*np.sum(z[:,:2,None]*jac[:,:2],axis=1),
                              -2*z[:,2,None]*jac[:,2]))
        return .999**2-np.r_[np.sum(z[:,:2]**2,axis=1),z[:,2]**2]
    fit=minimize(cost,np.zeros_like(goal),jac=True,method='SLSQP',
                 constraints=dict(type='ineq',fun=constraint,jac=lambda x:constraint(x,True)),
                 options=dict(ftol=1.e-7,maxiter=200))
    require(fit.success and np.min(constraint(fit.x))>=-1.e-5,'Pose constraint solver failed')
    return odom+(scale*fit.x).reshape(n,3)


def solve(odom,t,local,fit,limit_motion=True):
    """Rigid planar scan-to-map ICP. Robust plane factors and continuous encoder links."""
    n=len(t)
    tree=cKDTree(fit)
    q=odom.copy()
    prior=diags(np.tile(1/np.square([.16,.16,.025]),n))
    sample=[p[::5][::max(1,int(np.ceil(len(p[::5])/700)))] for p in local]
    owner=np.repeat(np.arange(n),[len(p) for p in sample])
    count=0
    for limit,scale,iterations in ((.35,.09,10),(.20,.045,8),(.10,.022,8)):
        for _ in range(iterations):
            count+=1
            src=np.vstack([world(p,u) for p,u in zip(sample,q)])
            d,j=tree.query(src,k=16,distance_upper_bound=limit,workers=2)
            select=np.isfinite(d[:,-1])
            patch=tree.data[j[select]]
            target=patch.mean(1)
            u=patch-target[:,None,:]
            eig,vec=np.linalg.eigh(u.transpose(0,2,1)@u)
            plane=vec[:,:,0]
            ratio=eig[:,0]/np.maximum(eig[:,1],1.e-10)
            err=np.sum((src[select]-target)*plane,axis=1)
            group=owner[select]
            arm=src[select,:2]-q[group,:2]
            jac=np.column_stack((plane[:,:2],arm[:,0]*plane[:,1]-arm[:,1]*plane[:,0]))
            ok=(ratio<.50)&(eig[:,1]>1.e-6)&(np.abs(err)<3*scale)
            weights=np.clip(1.-ratio/.5,0,1)/(1+(err/scale)**2)
            weights*=ok*32/(700*.03**2)
            rows=np.repeat(np.arange(len(jac)),3)
            cols=(3*group[:,None]+np.arange(3)).ravel()
            a=coo_matrix((jac.ravel(),(rows,cols)),shape=(len(jac),3*n)).tocsr()
            c,r=sparse_links(q,odom,t)
            h=a.T@diags(weights)@a+c.T@c+prior
            rhs=-a.T@(weights*err)-c.T@r-prior@(q-odom).ravel()
            step=spsolve(h,rhs).reshape(n,3)
            require(np.isfinite(step).all(),'Invalid pose update')
            q+=step
            if np.max(np.abs(step))<.0001:
                break
    return (constrained(q,odom,t,h) if limit_motion else q),count


def validation(tree,local,q,fold):
    # Fixed 90 mm caps charge missing observations. Each subset uses original
    # mobile pixels withheld from fitting. No synthesized points.
    scores=[]
    for p,u in zip(local,q):
        measured=world(p[fold::5][::max(1,int(np.ceil(len(p[fold::5])/2000)))],u)
        d=tree.query(measured,distance_upper_bound=.09)[0]
        scores.append([float(np.minimum(d,.09).mean()) if len(d) else .09,
                       float(np.isfinite(d).mean()) if len(d) else 0.])
    return np.asarray(scores)


def links(q,odom,t):
    factors,sigma=motion(odom,t)
    r=factors(q-odom)
    xy=np.linalg.norm(r[:,:2],axis=1)
    return dict(xy_flags=int((xy>3*sigma[:,0]).sum()),yaw_flags=int((abs(r[:,2])>3*sigma[:,2]).sum()),
                max_xy_m=float(xy.max()),max_yaw_rad=float(abs(r[:,2]).max()),
                max_translation_m=float(np.linalg.norm((q-odom)[:,:2],axis=1).max()),
                max_rotation_rad=float(np.abs((q-odom)[:,2]).max()))


def qualify(poses,odom,t,screen,prior):
    e,s=screen.T
    good=(s>=.5)&((e<.98*prior[:,0]) | (e<=.030))
    diag=links(poses,odom,t)
    coherent=(diag['xy_flags']==0 and diag['yaw_flags']==0 and
              diag['max_translation_m']<.25 and diag['max_rotation_rad']<.055)
    return good,coherent,diag


def register(frames,pixels,depths,groups):
    """Fit on one pixel fold, select views on a second and validate on a third."""
    require(eligible(frames,pixels),'Sequence outside bounded pose graph profile')
    odom=np.asarray([f['odometry'] for f in frames],float)
    t=np.asarray([f['t'] for f in frames],float)
    require(np.isfinite(odom).all() and np.isfinite(t).all() and np.all(np.diff(t)>=0),
            'Invalid measured pose or timestamp')
    local=[deproject(p,d) for p,d in zip(pixels,depths,strict=True)]
    fit,gate,test=groups
    report=dict(version=VERSION,method='constrained joint ICP',accepted=False,
                index_counts=list(map(len,groups)),bounds=dict(xy_m=.25,yaw_rad=.055,link_sigma=3),
                gate=dict(cap_m=.09,min_support=.5,improve_ratio=.98,close_m=.030),
                folds=dict(fit=0,screen=1,validation=3,period=5))
    if min(map(len,groups))<16:
        return dict(report,reason='insufficient map geometry'),None,None
    try:
        q,count=solve(odom,t,local,fit)
    except (ValueError,np.linalg.LinAlgError) as err:
        return dict(report,reason=str(err)),None,None
    screen_tree=cKDTree(gate)
    screen=validation(screen_tree,local,q,1)
    good,coherent,diag=qualify(q,odom,t,screen,validation(screen_tree,local,odom,1))
    check=cKDTree(test)
    before=validation(check,local,odom,3)[:,0]
    after=validation(check,local,q,3)[:,0]
    approved=bool(coherent and good.any() and after.mean()<before.mean()
                  and after[good].mean()<before[good].mean())
    report.update(accepted=approved,bounded=coherent,motion=diag,iterations=count,
                  held_out=len(t),before_m=float(before.mean()),after_m=float(after.mean()),
                  retained_before_m=float(before[good].mean()) if good.any() else None,
                  retained_after_m=float(after[good].mean()) if good.any() else None)
    if not approved:
        return dict(report,reason='motion or independent geometry validation failed'),None,None
    report.update(accepted_frames=int(good.sum()),rejected_frames=int((~good).sum()),odometry_frames=0)
    details=[dict(method=report['method'],used=bool(k),gate_mean_m=float(e),
                  support_fraction=float(s),validation_m=float(a))
             for k,(e,s),a in zip(good,screen,after)]
    return report,q,details


def trial(source,out,limit_motion=True):
    start=time.perf_counter()
    data,odom,t,local=dataset(source,out)
    fit,gate,test=split(out)
    original=np.array([f['estimate'] for f in data['frames']])
    q,count=solve(odom,t,local,fit,limit_motion)
    poses=dict(odom=odom,original=original,graph=q)
    info=dict(source=source.name,source_fusion_sha256=sha(source/'fusion.json'),
              index_counts=list(map(len,(fit,gate,test))),iterations=count,
              motion={k:links(v,odom,t) for k,v in poses.items()})
    gt=cKDTree(gate)
    screen={k:validation(gt,local,v,1) for k,v in poses.items()}
    # A frame requires geometric support plus either a validated improvement
    # over its wheel prior or close agreement already. No grade feedback.
    good,coherent,_=qualify(q,odom,t,screen['graph'],screen['odom'])
    check=cKDTree(test)
    held={k:validation(check,local,v,3 if limit_motion else 2) for k,v in poses.items()}
    info.update(coherent=bool(coherent),kept_frames=int(good.sum()),
                kept_measurements=sum(len(p) for p,k in zip(local,good) if k),
                gate_mm={k:float(x[:,0].mean()*1000) for k,x in screen.items()},
                unused_mm={k:float(x[:,0].mean()*1000) for k,x in held.items()},
                unused_kept_mm={k:float(x[good,0].mean()*1000) for k,x in held.items()} if good.any() else {},
                runtime_s=round(time.perf_counter()-start,3))
    print(json.dumps(info,indent=2))
    info.update(poses=q.tolist(),verified=good.tolist(),
                screen=screen['graph'].tolist(),unused=held['graph'].tolist())
    return info


def export(source,out,trial_path):
    """Materialize compact mobile replays. Keep original full frames and fixed PLY read-only."""
    from .mobile_scan import write_ply
    from .mobile_scan_registration import SupportFilter
    record=json.loads(trial_path.read_text())
    require(record['source']==source.name and
            record['source_fusion_sha256']==sha(source/'fusion.json'),'Changed capture')
    data,odom,t,local=dataset(source,out)
    q=np.array(record['poses'])
    motion_check=links(q,odom,t)
    require(record['coherent'] and motion_check==record['motion']['graph'] and
            record['unused_mm']['graph']<record['unused_mm']['original'],'Unqualified trajectory')
    support=SupportFilter(json.loads((source/'run.json').read_text()))
    with np.load(source/'mobile_evidence.npz',allow_pickle=False) as obs:
        pixels,depth,reasons=obs['raw_pixel'],obs['raw_depth_mm'],obs['reason']
    for variant,selected in [('continuous',[True]*len(q)),('supported',record['verified'])]:
        dest=out/variant
        dest.mkdir(exist_ok=False)
        codes=reasons.copy()
        cloud=[]
        frames=[]
        n=0
        for i,(orig,pose,p,ok) in enumerate(zip(data['frames'],q,local,selected,strict=True)):
            sl=slice(orig['raw_start'],orig['raw_start']+orig['raw_count'])
            if not ok:
                cs=codes[sl]
                cs[cs==0]=5
            v=world(p,pose).astype('<f4') if ok else np.empty((0,3),dtype='<f4')
            require(support.keep(v,final=True).all(),'Unresolved apparatus overlap')
            frames.append(dict(orig,start=n,added=len(v),estimate=pose.tolist(),
                            registration=dict(method='constrained joint ICP',used=ok,
                                gate_mean_m=record['screen'][i][0],support_fraction=record['screen'][i][1])))
            cloud.append(v)
            n+=len(v)
        keep=codes==0
        require(n==int(keep.sum()) and n>0,'Missing measurements')
        write_ply(dest/'mobile.ply',*cloud)
        np.savez(dest/'mobile_evidence.npz',pixel=pixels[keep],depth_mm=depth[keep],
                 raw_pixel=pixels,raw_depth_mm=depth,reason=codes)
        report=dict(data,frames=frames,mobile_points=n,merged_points=n+data['fixed_points'],
                    trajectory_fit=motion_check,variant=variant,source=source.name,
                    source_fusion_sha256=record['source_fusion_sha256'],trial_sha256=sha(trial_path),
                    registration_index=record['index_counts'][0],
                    retention=dict(data['retention'],retained=n,pose_uncertain=int((codes==5).sum())),
                    provenance='Original fixed PLY followed by separately reconstructed mobile PLY. '
                               'Original sensor pixels in time order. Code 5 means the view failed support checks. '
                               'Native depth frames referenced read-only from the source. No new physical run.',
                    sha256={'scan.ply':data['sha256']['scan.ply'],'mobile.ply':sha(dest/'mobile.ply'),
                            'mobile_evidence.npz':sha(dest/'mobile_evidence.npz')})
        (dest/'fusion.json').write_text(json.dumps(report,indent=2,allow_nan=False))
        print(variant,report['retention'],report['sha256'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('--index',action='store_true')
    p.add_argument('--trial')
    p.add_argument('--unconstrained',action='store_true')
    p.add_argument('--export',type=Path)
    args=p.parse_args()
    if args.index:
        index(args.source,args.out)
    if args.export:
        export(args.source,args.out,args.export)
    if args.trial:
        report=trial(args.source,args.out,not args.unconstrained)
        with (args.out/(args.trial+'.json')).open('x',encoding='utf8') as fp:
            json.dump(report,fp,indent=2,allow_nan=False)
