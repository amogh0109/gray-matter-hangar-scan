"""Measured-map opportunity ranking for R09 candidate optical viewpoints.

This is a planning proxy. No surface reconstruction, assessment samples,
physics state or claimed coverage is involved.
"""
import numpy as np
from scipy.spatial import cKDTree

from .r08_optical import CFG
from .r09_plan import PATCH,keys


HALF = np.tan(np.deg2rad(np.asarray(CFG['fov_deg']))/2)
NEAR,FAR = CFG['range_m']
ANGLE_BINS = 128


def cross_station_offsets(index,sample,spans,stride):
    """Compare plane-normal means of separately measured station samples.

    Uses native deterministic sample rows; groups repeated passes by the
    physical commercial scanner ID. A curved or multilayer patch can still
    produce disagreement, so the result is a ranking signal only.
    """
    patch_keys = keys(index['xyz'],PATCH)
    order = np.argsort(patch_keys)
    sorted_keys = patch_keys[order]
    if len(np.unique(sorted_keys)) != len(sorted_keys):
        raise ValueError('Expected unique measured patches')
    stations = sorted(set(int(s['id']) for s in spans))
    sid_index = {sid:i for i,sid in enumerate(stations)}
    by_span = np.array([sid_index[int(s['id'])] for s in spans])
    stops = np.array([s['offset']+s['points'] for s in spans])
    shape = (len(order),len(stations))
    counts = np.zeros(shape,np.int64)
    sums = np.zeros(shape)
    square = np.zeros(shape)
    normals = index['normals']
    for start in range(0,len(sample),250000):
        p = np.asarray(sample[start:start+250000])
        cell = keys(p,PATCH)
        pos = np.searchsorted(sorted_keys,cell).clip(0,len(order)-1)
        pick = sorted_keys[pos] == cell
        patch = order[pos[pick]]
        row = (start + np.flatnonzero(pick))*int(stride)
        source = by_span[np.searchsorted(stops,row,side='right')]
        res = np.sum((p[pick]-index['xyz'][patch])*normals[patch],axis=1)
        np.add.at(counts,(patch,source),1)
        np.add.at(sums,(patch,source),res)
        np.add.at(square,(patch,source),res**2)
    valid = counts>=6
    means = sums/np.maximum(counts,1)
    var = np.maximum(0,square/np.maximum(counts,1)-means**2)
    # Constrain to patches where at least two independently sampled stations
    # have a sufficiently stable local normal distribution.
    valid &= var <= .015**2
    usable = (valid.sum(1)>=2) & (np.linalg.norm(normals,axis=1)>.9)
    low = np.min(np.where(valid,means,np.inf),axis=1)
    high = np.max(np.where(valid,means,-np.inf),axis=1)
    offset = np.zeros(len(order))
    offset[usable] = high[usable]-low[usable]
    return offset,usable


def _project(points,camera):
    local = (points-camera[:3,3])@camera[:3,:3]
    depth = local[:,2]
    uv = local[:,:2]/np.maximum(depth[:,None],1.e-6)/HALF
    inside = ((depth>=NEAR)&(depth<=FAR)&(abs(uv)<=.90).all(1))
    return uv,depth,inside


def _pixel(uv):
    ij = np.clip(((uv+1)*ANGLE_BINS/2).astype(int),0,ANGLE_BINS-1)
    return ij[:,0]*ANGLE_BINS+ij[:,1]


class SurfaceOpportunity:
    """Rank broad unresolved measured support inside a candidate footprint."""
    def __init__(self,index,offsets=None,offset_valid=None):
        self.index = index
        n = len(index['rows'])
        self.offsets = np.zeros(n) if offsets is None else np.asarray(offsets,float)
        self.offset_valid = np.zeros(n,bool) if offset_valid is None else np.asarray(offset_valid,bool)
        if self.offsets.shape!=(n,) or self.offset_valid.shape!=(n,):
            raise ValueError('Station comparison must match the patch index')
        self.valid_witness = np.arange(index['witnesses'].shape[1])[None,:]<index['witness_count'][:,None]
        self.broad = np.zeros(n)
        for i,w in enumerate(index['witnesses']):
            ordered = w[self.valid_witness[i]]
            if len(ordered)>=3:
                singular = np.linalg.svd(ordered-ordered.mean(0),compute_uv=False)
                # Witness spread penalizes cells containing only a short edge.
                # These five samples do not establish the true patch area.
                self.broad[i] = min(1.,singular[0]*singular[1]/PATCH**2)
        density = np.clip(index['spacing_m']/.003-1,0,3)
        discrepancy = np.clip(self.offsets/.0015-1,0,3)*self.offset_valid
        self.density = density*self.broad
        self.discrepancy = discrepancy*self.broad
        self.priority = self.density+self.discrepancy+self.broad*.20*index['frontier']
        self.weak = (self.density>.25)|(self.discrepancy>.25)

    def target_priority(self,mission=None,radius=.66):
        """Spread opportunity to overlapping measured aim rows for global routing."""
        xyz = self.index['xyz']
        active = self.weak.copy()
        if mission is not None:
            active &= ~mission.done
        if not active.any():
            return np.zeros(len(xyz))
        tree = cKDTree(xyz[active])
        priorities = self.priority[active]
        result = np.zeros(len(xyz))
        for i,ids in enumerate(tree.query_ball_point(xyz,radius)):
            if len(ids):
                result[i] = priorities[ids].sum()
        return result

    def evaluate(self,camera,mission=None):
        camera = np.asarray(camera,float)
        index = self.index
        xyz = index['xyz']
        reachable = np.linalg.norm(xyz-camera[:3,3],axis=1)<3.15
        if mission is not None:
            reachable &= ~mission.done
        chosen = np.flatnonzero(reachable)
        if not len(chosen):
            return dict(weight=0.,visible_patches=0,weak_patches=0,disagreeing_patches=0)
        witness = index['witnesses'][chosen].reshape(-1,3)
        uv,z,inside = _project(witness,camera)
        # Known measured returns can veto a predicted sightline. A sparse
        # angular raster cannot establish clearance or discover hidden truth.
        nearby = index['landmarks']
        if mission is not None:
            ids = mission.obstacles.query_ball_point(camera[:3,3],3.15)
            nearby = nearby[ids]
        else:
            nearby = nearby[np.linalg.norm(nearby-camera[:3,3],axis=1)<3.15]
        pu,pz,pvalid = _project(nearby,camera)
        depth = np.full(ANGLE_BINS**2,np.inf)
        np.minimum.at(depth,_pixel(pu[pvalid]),pz[pvalid])
        indices = _pixel(uv)
        inside &= z<=depth[indices]+.04
        visible = inside.reshape(len(chosen),-1)&self.valid_witness[chosen]
        fraction = visible.sum(1)/np.maximum(index['witness_count'][chosen],1)
        chosen = chosen[fraction>=.60]
        if not len(chosen):
            return dict(weight=0.,visible_patches=0,weak_patches=0,disagreeing_patches=0)
        direction = xyz[chosen]-camera[:3,3]
        dot = np.abs(np.sum(index['normals'][chosen]*direction,axis=1))/np.maximum(np.linalg.norm(direction,axis=1),.001)
        incidence = np.where(np.linalg.norm(index['normals'][chosen],axis=1)>.9,dot,.35)
        adequate = incidence>=.35
        chosen,incidence = chosen[adequate],incidence[adequate]
        weight = float(np.sum(self.priority[chosen]*incidence))
        return dict(weight=weight,visible_patches=len(chosen),
                    weak_patches=int(np.count_nonzero(self.density[chosen]>.25)),
                    disagreeing_patches=int(np.count_nonzero(self.discrepancy[chosen]>.25)))
