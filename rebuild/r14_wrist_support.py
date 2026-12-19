"""Native measured surface-support probes for wrist viewpoint ranking only."""
from functools import lru_cache
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull, cKDTree

from .r09_deficiency import predicted, shortlist
from .r10_detail import neighborhoods
from .r09_store import measured
from .r08_optical import local, CFG, slopes


def plane_probes(center,points,incomplete):
    """Enclosed measured planar hypotheses, never emitted as scan points."""
    if incomplete or len(points)<20:
        return None
    p=points.astype(float)-center
    _,axes=np.linalg.eigh(np.cov(p.T));h=p@axes[:,0]
    p=p[abs(h-np.median(h))<.006]
    if len(p)<20:return None
    eig,axes=np.linalg.eigh(np.cov(p.T))
    if eig[1]<2e-6 or eig[0]>.12*eig[1]:return None
    try:hull=ConvexHull(p@axes[:,1:])
    except Exception:return None
    grid=np.mgrid[-.012:.0121:.003,-.012:.0121:.003].reshape(2,-1).T
    grid=grid[np.linalg.norm(grid,axis=1)<=.012]
    grid=grid[(grid@hull.equations[:,:2].T+hull.equations[:,2]<-.003).all(axis=1)]
    if len(grid)<12:return None
    probe=np.column_stack((np.full(len(grid),np.median(p@axes[:,0])),grid))@axes.T+center
    probe=probe[np.linalg.norm(probe-center,axis=1)<=.024-1e-5]
    if len(probe)<12:return None
    fixed=cKDTree(points).query(probe)[0]
    return probe,axes[:,0],fixed


def intersection(probes,T):
    q=(probes-T[:3,3])@T[:3,:3];z=q[:,2]
    # Measured calibration's full native slope bounds, expanded by a 3 mm
    # sphere in optical coordinates. No true or ideal simulated viewpoint.
    low,high=_slope_bounds()
    margin=.00301*(1+np.maximum(abs(low),abs(high)))
    return ((z>=CFG['range_m'][0]-.00301)&(z<=CFG['range_m'][1]+.00301)&
            (q[:,:2]>=z[:,None]*low-margin).all(1)&(q[:,:2]<=z[:,None]*high+margin).all(1))


@lru_cache(maxsize=1)
def _slope_bounds():
    s=slopes()
    return s.min(0).astype(float),s.max(0).astype(float)


def add_xyz(probes,distance,points):
    """Update exact nearest measured 3 mm support for live accepted XYZ."""
    p=np.asarray(points)
    if not len(p):return
    desired=np.flatnonzero((distance>.003)&((probes>=p.min(0)-.003)&(probes<=p.max(0)+.003)).all(1))
    if not len(desired):return
    lo=probes[desired].min(0)-.003;hi=probes[desired].max(0)+.003
    selected=p[((p>=lo)&(p<=hi)).all(1)]
    if len(selected):distance[desired]=np.minimum(distance[desired],cKDTree(selected).query(probes[desired],distance_upper_bound=.003)[0])


def add_archive(support,jobs,expected_manifest,progress=print,*,current_manifest=None):
    probes=support['probes'];dist=support['distance_m'];sources=[]
    for job in jobs:
        job=Path(job); path=job/'motion/fusion.json'; raw=path.read_bytes();f=json.loads(raw)
        manifest=job/'fixed/run.json'; prior_raw=manifest.read_bytes()
        prior_sha=hashlib.sha256(prior_raw).hexdigest()
        compatibility='exact'
        if prior_sha!=expected_manifest:
            prior=json.loads(prior_raw)
            # Allow a strictly appended measured detail campaign in the
            # identical estimated frame; never a moved fixture, different
            # object, pose recalibration or reprocessed earlier span.
            keys=('upload_sha256','physical_layout_sha256','hardware_profile','build_hashes','stations')
            if (current_manifest is None or not all(prior.get(k)==current_manifest.get(k) for k in keys)
                    or prior['spans']!=current_manifest['spans'][:len(prior['spans'])]):
                raise ValueError('Prior wrist belongs to a different measured fixed map')
            compatibility='identical original measured spans, appended detail only'
        used=0;seen=0
        for i,frame in enumerate(f['frames']):
            if not frame['accepted']:continue
            seen+=1;T=np.asarray(frame['estimated_world_T_camera'])
            selected=np.flatnonzero((dist>.003)&intersection(probes,T))
            if not len(selected):continue
            depth,ids=measured(job/'motion',i,frame)
            # Keep original calibrated native returns, project only those
            # within a bounding box of possible nearby deficiency probes.
            q=(probes[selected]-T[:3,3])@T[:3,:3]
            lo=q.min(0)-.00301;hi=q.max(0)+.00301
            chunks=[]
            for j in range(0,len(ids),150000):
                pick=ids[j:j+150000];p=local(pick,depth.ravel()[pick]);mask=((p>=lo)&(p<=hi)).all(1)
                if mask.any():chunks.append(p[mask])
            if chunks:
                pts=(np.concatenate(chunks)@T[:3,:3].T+T[:3,3]).astype('<f4')
                dis=cKDTree(pts).query(probes[selected],distance_upper_bound=.003)[0]
                dist[selected]=np.minimum(dist[selected],dis)
            used+=1
        if seen!=f['accepted_frames']:raise ValueError('Prior native accepted count mismatch')
        sources.append(dict(job=str(job),fusion_sha256=hashlib.sha256(raw).hexdigest(),accepted=seen,
                            neighborhood_frames_read=used,fixed_manifest_sha256=prior_sha,compatibility=compatibility))
        progress(f'Prior measured wrist support {job.name}: {seen} accepted records, {used} intersecting native reads; {int((dist>.003).sum())} unresolved probes')
    support['archive_sources']=sources


def build(manifest,index,manifest_sha,prior_jobs=(),*,anchor_ids=None,anchors=128,progress=print):
    """Bounded exact native fixed neighborhoods plus positive prior wrist support."""
    if anchor_ids is None:
        score,_,_=predicted(index,manifest)
        anchor_ids=shortlist(index,score,anchors)
    anchor_ids=np.asarray(anchor_ids,int)
    probe=[];norm=[];rows=[];fixed=[]
    for start in range(0,len(anchor_ids),128):
        ids=anchor_ids[start:start+128];centers=index['xyz'][ids]
        for i,(p,_,n) in zip(ids,neighborhoods(manifest,centers),strict=True):
            r=plane_probes(index['xyz'][i],p,n)
            if r is None:continue
            pts,normal,d=r;probe.append(pts);fixed.append(d)
            norm.append(np.broadcast_to(normal,pts.shape));rows.append(np.full(len(pts),i,int))
        progress(f'Exact measured fixed probe batch {min(start+128,len(anchor_ids))}/{len(anchor_ids)}')
    if not probe:raise ValueError('No enclosed measured probe support')
    support=dict(probes=np.concatenate(probe),normals=np.concatenate(norm),patch_index=np.concatenate(rows),
                 fixed_distance_m=np.concatenate(fixed),manifest_sha256=manifest_sha)
    support['distance_m']=support['fixed_distance_m'].copy()
    add_archive(support,prior_jobs,manifest_sha,progress,current_manifest=manifest)
    return support


def save(path,support):
    path=Path(path)
    with path.open('xb') as f:
        np.savez_compressed(f,**{k:v for k,v in support.items() if k!='archive_sources'},
                            archive_sources_json=json.dumps(support.get('archive_sources',[])))


def load(path,manifest_sha):
    with np.load(path,allow_pickle=False) as z:
        result=dict(z)
    if str(result['manifest_sha256'])!=manifest_sha:raise ValueError('Changed fixed planning support')
    result['archive_sources']=json.loads(str(result.pop('archive_sources_json')))
    return result
