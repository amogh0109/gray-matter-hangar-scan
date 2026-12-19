"""Measured native-density witnesses for coverage-directed view ranking only."""
import json
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull,cKDTree

from .r08_optical import CFG,NEAR,FAR,W,H,slopes
from .r08_sensor import recover
from .r09_density_probe import pose_uncertainty
from .r09_store import measured
from .r10_detail import neighborhoods


RADIUS=.027
PROBE_RADIUS=.012
STEP=.002
THRESHOLD=.003


def local_witnesses(center,points,heads,incomplete):
    """Contained tangent-plane diagnostic at a measured anchor, never cloud output."""
    if incomplete or len(points)<20:
        return None
    p=np.asarray(points,float)-center
    _,axes=np.linalg.eigh(np.cov(p.T));height=p@axes[:,0]
    keep=abs(height-np.median(height))<.006
    p,heads=p[keep],heads[keep]
    if len(p)<20:return None
    eig,axes=np.linalg.eigh(np.cov(p.T))
    if eig[1]<2e-6 or eig[0]>.12*eig[1]:return None
    normal=axes[:,0];height=p@normal;offset=float(np.median(height))
    head_offsets=[float(np.median(height[heads==h])) for h in np.unique(heads) if (heads==h).sum()>=5]
    if len(head_offsets)>1 and np.ptp(head_offsets)>.003:return None
    tangent=p@axes[:,1:]
    try:hull=ConvexHull(tangent)
    except Exception:return None
    grid=np.mgrid[-PROBE_RADIUS:PROBE_RADIUS+STEP/2:STEP,-PROBE_RADIUS:PROBE_RADIUS+STEP/2:STEP].reshape(2,-1).T
    grid=grid[np.linalg.norm(grid,axis=1)<=PROBE_RADIUS+1e-9]
    grid=grid[(grid@hull.equations[:,:2].T+hull.equations[:,2]<-.003).all(1)]
    if len(grid)<12:return None
    probes=np.column_stack((np.full(len(grid),offset),grid))@axes.T
    nearest=cKDTree(p).query(probes)[0]
    return probes+center,normal,nearest


class NoveltyMap:
    """Measured support proxy for finite confirmed neighborhoods, not surface truth."""
    def __init__(self,row_ids,centers,normals,probes,owner,nearest):
        self.row_ids=np.asarray(row_ids,np.int64);self.centers=np.asarray(centers,float)
        self.normals=np.asarray(normals,float);self.probes=np.asarray(probes,float).reshape(-1,3)
        self.owner=np.asarray(owner,int);self.nearest=np.asarray(nearest,float)
        self.fixed_nearest=self.nearest.copy();self.lookup={int(row):i for i,row in enumerate(self.row_ids)}
        self.tree=cKDTree(self.probes) if len(self.probes) else None

    def counts(self):
        return np.bincount(self.owner[self.nearest>THRESHOLD],minlength=len(self.row_ids))

    def available(self,row):
        i=self.lookup.get(int(row))
        return 0 if i is None else int(np.count_nonzero((self.owner==i)&(self.nearest>THRESHOLD)))

    def row_priorities(self,patches):
        """Only verified sparse rows receive positive coverage-target priority."""
        values={int(r):int(n) for r,n in zip(self.row_ids,self.counts(),strict=True)}
        return np.array([values.get(int(r),0) for r in patches['rows']],float)

    def feedback(self,points):
        """Update nearest support from actual registered and accepted XYZ only."""
        p=np.asarray(points)
        if not len(p) or not len(self.probes):return 0
        if p.ndim!=2 or p.shape[1]!=3 or not np.isfinite(p).all():raise ValueError('Invalid registered measurements')
        lo=p.min(0)-THRESHOLD;hi=p.max(0)+THRESHOLD
        ids=np.flatnonzero((self.nearest>THRESHOLD)&((self.probes>=lo)&(self.probes<=hi)).all(1))
        if not len(ids):return 0
        d=cKDTree(p).query(self.probes[ids],distance_upper_bound=np.nextafter(THRESHOLD,np.inf))[0]
        self.nearest[ids]=np.minimum(self.nearest[ids],d)
        return int(np.count_nonzero(self.nearest[ids]<=THRESHOLD))

    def view_gain(self,camera,covariance=None):
        """Predicted sparse probe support in a nominal measured-camera footprint."""
        T=np.asarray(camera,float)
        ids=np.flatnonzero(self.nearest>THRESHOLD)
        if not len(ids):return dict(witnesses=0,weighted_gain=0.,proxy_area_m2=0.,rows=[])
        local=(self.probes[ids]-T[:3,3])@T[:3,:3];z=local[:,2]
        half=np.tan(np.deg2rad(np.asarray(CFG['fov_deg']))/2)
        keep=(z>=NEAR)&(z<=FAR)&(abs(local[:,:2])<=.90*np.maximum(z[:,None],0)*half).all(1)
        ids=ids[keep];local=local[keep];z=z[keep]
        if not len(ids):return dict(witnesses=0,weighted_gain=0.,proxy_area_m2=0.,rows=[])
        normal=self.normals[self.owner[ids]];ray=self.probes[ids]-T[:3,3]
        incidence=np.abs(np.einsum('ij,ij->i',ray,normal))/np.maximum(.001,np.linalg.norm(ray,axis=1))
        # Conservative native angular footprint estimate, independent of score.
        footprint=np.maximum(z*2*half[0]/W,z*2*half[1]/H)/np.maximum(.001,incidence)
        keep=(incidence>=.30)&(footprint<=THRESHOLD)
        ids=ids[keep];incidence=incidence[keep]
        if not len(ids):return dict(witnesses=0,weighted_gain=0.,proxy_area_m2=0.,rows=[])
        quality=incidence.copy()
        owners=np.unique(self.owner[ids])
        if covariance is not None:
            for o in owners:
                uncertainty=pose_uncertainty(T,covariance,self.centers[o],self.normals[o])
                quality[self.owner[ids]==o]/=1+uncertainty['normal_sigma_m']/THRESHOLD+uncertainty['tangent_sigma_m']/THRESHOLD
        return dict(witnesses=len(ids),weighted_gain=float(quality.sum()),proxy_area_m2=float(len(ids)*STEP**2),
                    rows=self.row_ids[owners].tolist(),status='Measured planar support proxy; unknown occlusion and accuracy remain')

    def seed_native(self,job,progress=print):
        """Query only candidate neighborhoods in actual previously accepted wrist frames."""
        job=Path(job);fusion=json.loads((job/'motion/fusion.json').read_bytes())
        if not len(self.probes):return 0
        changed=0;frames_used=0
        # Do not reconstruct all historical cloud rows when the camera cannot
        # have observed an actionable anchor neighborhood.
        aperture=slopes();low=aperture.min(0);high=aperture.max(0)
        for i,frame in enumerate(fusion['frames']):
            if not frame['accepted']:continue
            T=np.asarray(frame['estimated_world_T_camera']);active=np.flatnonzero(self.counts()>0)
            if not len(active):break
            q=(self.centers[active]-T[:3,3])@T[:3,:3];z=q[:,2]
            margin=RADIUS;ok=(z>=NEAR-margin)&(z<=FAR+margin)
            for axis in (0,1):
                ok&=(q[:,axis]>=low[axis]*z-margin*(1+abs(low[axis])))&(q[:,axis]<=high[axis]*z+margin*(1+abs(high[axis])))
            if not ok.any():continue
            q=q[ok];active=active[ok]
            if frame!=json.loads((job/'motion/mr130'/f'{i:05d}.json').read_bytes()):raise ValueError('Changed accepted frame receipt')
            image,ids=measured(job/'motion',i,frame)
            depth=image.ravel()[ids]
            chosen=np.zeros(len(ids),bool)
            for center in q:
                candidates=np.flatnonzero(abs(depth-center[2])<=RADIUS)
                if not len(candidates):continue
                p=aperture[ids[candidates]]*depth[candidates,None]
                chosen[candidates[(np.linalg.norm(p-center[:2],axis=1)<=RADIUS)]]=True
            if not chosen.any():continue
            xyz=recover(ids[chosen],image,T);changed+=self.feedback(xyz);frames_used+=1
        progress(f'{job.name}: {frames_used} accepted native views intersected measured probe neighborhoods; {changed} witness cells supported')
        return changed

    def save(self,path):
        with Path(path).open('xb') as f:
            np.savez_compressed(f,row_ids=self.row_ids,centers=self.centers,normals=self.normals,probes=self.probes,
                                owner=self.owner,nearest=self.nearest,fixed_nearest=self.fixed_nearest)


def build(manifest,patches,candidate_rows,progress=print):
    """Confirm bounded target list from native fixed rays and estimated poses."""
    index={int(row):i for i,row in enumerate(patches['rows'])}
    selected=[index[int(r)] for r in dict.fromkeys(candidate_rows) if int(r) in index]
    ids=[];centers=[];normals=[];probes=[];owner=[];nearest=[]
    for start in range(0,len(selected),32):
        batch=selected[start:start+32];xyz=patches['xyz'][batch]
        for i,center,(p,h,n) in zip(batch,xyz,neighborhoods(manifest,xyz),strict=True):
            result=local_witnesses(center,p,h,n)
            if result is None:continue
            q,normal,d=result
            owner.extend([len(ids)]*len(q));ids.append(patches['rows'][i]);centers.append(center);normals.append(normal)
            probes.extend(q);nearest.extend(d)
        progress(f'Native gap neighborhoods {min(start+32,len(selected))}/{len(selected)}, confirmed {len(ids)}')
    return NoveltyMap(ids,centers,normals,probes,owner,nearest)
