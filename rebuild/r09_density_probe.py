"""On-demand native-resolution measured neighborhoods for next-view selection."""
import math
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree,ConvexHull
from . import r08_compact as compact


def bounds(ids,keys):
    """Vectorized binary search on memory-mapped strided uint32 fields."""
    keys=np.asarray(keys,np.int64)
    lo=np.zeros(keys.shape,np.int64)
    hi=np.full(keys.shape,len(ids),np.int64)
    while np.any(lo<hi):
        mid=(lo+hi)//2
        less=ids[np.minimum(mid,len(ids)-1)]<keys
        lo=np.where((lo<hi)&less,mid+1,lo)
        hi=np.where((lo<hi)&~less,mid,hi)
    return lo


def intervals(center,eye,rotation,a,e,radius):
    local=(center-eye)@rotation
    d=np.linalg.norm(local)
    if d<=radius:
        return None
    az=math.atan2(local[1],local[0])%(2*np.pi)
    el=math.atan2(local[2],np.hypot(*local[:2]))
    cone=math.asin(radius/d)
    if el+cone<e[0] or el-cone>e[-1]:
        return np.empty((0,2),np.int64)
    # A ball can subtend every azimuth at the pole. Mark expensive windows unknown.
    if abs(el)+cone>=np.pi/2:
        return None
    half=math.asin(min(1.,math.sin(cone)/math.cos(el)))
    pitch=2*np.pi/len(a)
    c0=math.floor((az-half-a[0])/pitch)-1
    c1=math.ceil((az+half-a[0])/pitch)+1
    r0=max(0,int(np.searchsorted(e,el-cone))-1)
    r1=min(len(e),int(np.searchsorted(e,el+cone))+1)
    if c1-c0>512 or (c1-c0)*(r1-r0)>120000:
        return None
    col=np.arange(c0,c1+1,dtype=np.int64)%len(a)
    return np.column_stack((col*len(e)+r0,col*len(e)+r1))


def neighborhoods(folder,centers,radius=.027,*,pass_id=None):
    """Return measured XYZ and head IDs within a finite ball around each anchor.

    A skipped near/polar angular window is flagged as incomplete, never as a hole.
    No object geometry, simulated sensor pose or reference evaluator enters.
    """
    folder=Path(folder)
    centers=np.asarray(centers,float)
    if (centers.ndim!=2 or centers.shape[1]!=3 or not np.isfinite(centers).all()
            or not 0<radius<=.04 or not 1<=len(centers)<=128):
        raise ValueError('Expected bounded measured anchor set')
    report=compact.load(folder)
    clouds=[[] for _ in centers]
    stations=[[] for _ in centers]
    incomplete=np.zeros(len(centers),int)
    if pass_id not in (None,0,1):
        raise ValueError('Unknown fixed pass')
    for root,span in compact._spans(folder,report):
        if pass_id is not None and root.name != f'pass{pass_id}':
            continue
        with np.load(root/span['evidence'],allow_pickle=False) as z:
            a,e=z['full_azimuth'],z['full_elevation']
        origin=np.asarray(span['xyz'])
        R=np.asarray(span['rotation'])
        ranges=[]
        which=[]
        for i,center in enumerate(centers):
            windows=intervals(center,origin,R,a,e,radius)
            if windows is None:
                incomplete[i]+=1
            elif len(windows):
                ranges.append(windows)
                which.extend([i]*len(windows))
        if not ranges:
            continue
        which=np.array(which)
        mm=np.memmap(compact.retained_path(root,span),mode='r',dtype=compact.EVIDENCE)
        ix=bounds(mm['ray_index'],np.concatenate(ranges))
        emit=compact._projection(root,span)
        for i in np.unique(which):
            subset=ix[which==i]
            records=[mm[lo:hi] for lo,hi in subset if hi>lo]
            if not records:
                continue
            points=emit(np.concatenate(records))
            keep=np.linalg.norm(points-centers[i],axis=1)<=radius
            points=points[keep]
            if len(points):
                clouds[i].append(points)
                stations[i].append(np.full(len(points),span['id'],np.int32))
        del mm
    return [(np.concatenate(p) if p else np.empty((0,3),'<f4'),
             np.concatenate(s) if s else np.empty(0,np.int32),int(n))
            for p,s,n in zip(clouds,stations,incomplete,strict=True)]


def pose_uncertainty(camera,covariance,center,normal):
    """Project estimated 6D camera covariance into local normal/tangent errors."""
    C=np.asarray(covariance,float)
    n=np.asarray(normal,float)
    lever=np.asarray(center)-np.asarray(camera)[:3,3]
    if C.shape!=(6,6) or not np.isfinite(C).all() or np.linalg.norm(n)<.9:
        raise ValueError('Expected estimated covariance and local measured normal')
    n=n/np.linalg.norm(n)
    x,y,z=lever
    jac=np.column_stack((np.eye(3),np.array([[0,z,-y],[-z,0,x],[y,-x,0]])))
    world=jac@C@jac.T
    tangent=np.eye(3)-np.outer(n,n)
    return dict(normal_sigma_m=float(np.sqrt(max(0,n@world@n))),
                tangent_sigma_m=float(np.sqrt(max(0,np.linalg.eigvalsh(tangent@world@tangent)[-1]))))


def support(center,points,heads,incomplete,station_models=None):
    """Local tangible density diagnostics on a plane inferred from measurements.

    Probe positions are hypothetical and only used for view ranking. No synthetic
    point can be fused from this module. Hull exterior and curved/ambiguous
    neighborhoods are unknown; sparse but enclosed planar samples are actionable.
    """
    center=np.asarray(center,float)
    row=dict(measured_neighbors=len(points),distinct_heads=len(np.unique(heads)),
             incomplete_windows=incomplete,status='unresolved local geometry')
    if len(points)<20 or incomplete:
        return row
    p=points.astype(float)-center
    _,axes=np.linalg.eigh(np.cov(p.T))
    height=p@axes[:,0]
    p50=np.median(height)
    good=abs(height-p50)<.006
    p=p[good]
    heads=heads[good]
    if len(p)<20:
        return row
    eig,axes=np.linalg.eigh(np.cov(p.T))
    if eig[1]<2e-6 or eig[0]>.12*eig[1]:
        return row
    height=p@axes[:,0]
    offset=np.median(height)
    tangent=p@axes[:,1:]
    try:
        hull=ConvexHull(tangent)
    except Exception:
        return row
    grid=np.mgrid[-.012:.0121:.003,-.012:.0121:.003].reshape(2,-1).T
    grid=grid[np.linalg.norm(grid,axis=1)<=.012]
    # Probes near the inferred boundary are not used as evidence of density.
    grid=grid[(grid@hull.equations[:,:2].T+hull.equations[:,2]<-.003).all(axis=1)]
    if len(grid)<12:
        return row
    probes=np.column_stack((np.full(len(grid),offset),grid))@axes.T
    nearest=cKDTree(p).query(probes)[0]
    offsets=[np.median(height[heads==sid]) for sid in np.unique(heads) if np.sum(heads==sid)>=5]
    cross=float(np.ptp(offsets)) if len(offsets)>=2 else None
    residual=float(np.median(abs(height-offset)))
    row.update(status='measured planar support proxy',normal=axes[:,0].tolist(),probes=len(grid),
               q50_nearest_m=float(np.median(nearest)),q90_nearest_m=float(np.quantile(nearest,.90)),
               max_nearest_m=float(nearest.max()),normal_residual_m=residual,cross_head_offset_m=cross,
               native_density_urgency=float(max(0,np.quantile(nearest,.90)/.003-1)+
                                             min(2,(cross or 0)/.003)+min(2,residual/.003)))
    if station_models:
        uncertainty=[]
        for sid in np.unique(heads):
            if np.sum(heads==sid)<5:
                continue
            model=station_models[int(sid)]
            ray=center-np.array(model['xyz'])
            d=np.linalg.norm(ray)
            cosine=abs(ray@axes[:,0])/max(d,1e-9)
            angle=d*np.deg2rad(8/3600)
            axial=.0004+np.clip((d-10)/15,0,1)*.0000375+max(0,d-25)*.0000025
            # Optical scatter only. Building residual is a separate empirical
            # registration consistency indicator, not a formal pose covariance.
            sigma=np.hypot(cosine*axial,angle*np.sqrt(max(0,1-cosine*cosine)))
            uncertainty.append((float(sigma),float(model['fit']['holdout_abs_mm_after'][1])*.001))
        if uncertainty:
            row['best_expected_optical_normal_sigma_m']=min(v[0] for v in uncertainty)
            row['best_building_fit_p90_m']=min(v[1] for v in uncertainty)
    return row


def probe(folder,centers):
    models={s['id']:s for s in compact.load(folder)['stations']}
    return [support(center,*data,station_models=models) for center,data in zip(centers,neighborhoods(folder,centers),strict=True)]
