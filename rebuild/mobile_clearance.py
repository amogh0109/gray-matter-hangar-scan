"""Navigation-only evidence from estimated fixed scanner rays, never true poses."""
import json
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree

PITCH = .20
HALF = .8


def checked_ids(ids):
    """IDs only, from measured records. Reserve four rover devices and retire S10."""
    ids=list(ids)
    if (not 1<=len(ids)<=16 or any(type(i) is not int or i==10 or not 1<=i<=20 for i in ids)
            or len(set(ids))!=len(ids)):
        raise ValueError('Invalid fixed station IDs or rover sensor reserve')
    return ids


def measured_ids(out):
    meta=Path(out)/'run.json'
    if meta.exists():
        return checked_ids(s['id'] for s in json.loads(meta.read_text(encoding='utf8'))['stations'])
    return None


def evidence_files(out):
    folder=Path(out)/'evidence'
    ids=measured_ids(out)
    if ids is None:
        found=sorted(folder.glob('S[0-9][0-9].npz'))
        ids=checked_ids(int(p.stem[1:]) for p in found) if found else []
    return [folder/f'S{i:02d}.npz' for i in ids]


def launch_alignment(initial, laser_hits):
    """One rigid map alignment from measured wall returns before the first frame.

    A single wall only observes yaw and its normal. Never constrain the
    tangent, or extrapolate wall visibility during the rest of the drive.
    """
    q=np.asarray(initial,float).copy()
    log=dict(method='wheel odometry, no qualified launch wall',initial=q.tolist(),
             applied=False,angular_units='radian',position_units='metre',
             frame='Single launch correction before first exposure. No mid-run resets.')
    xy=np.asarray(laser_hits)[:,:2]
    if len(xy)<60:
        return q,log
    c,s=np.cos(q[2]),np.sin(q[2])
    local=xy@np.array([[c,s],[-s,c]])
    world=local+q[:2]
    candidates=[]
    for axis,half in enumerate((40.,36.)):
        for side in (-1,1):
            wall=side*half
            ids=np.flatnonzero(np.abs(world[:,axis]-wall)<.16)
            if len(ids)<60 or np.ptp(local[ids,1-axis])<3.:
                continue
            candidates.append((len(ids),axis,wall,ids))
    if not candidates:
        return q,log
    _,axis,wall,ids=max(candidates,key=lambda e:e[0])
    test=np.arange(len(ids))%4==0
    p=local[ids]
    b=wall-world[ids,axis]
    a=np.column_stack((np.ones(len(ids)),p[:,1-axis]*(-1 if axis==0 else 1)))
    fit=np.zeros(2)
    for _ in range(5):
        residual=b-a@fit
        weights=(~test)/(1+(residual/.045)**2)
        normal=a.T*weights
        h=normal@a
        if np.linalg.cond(h)>500:
            return q,log
        fit=np.linalg.solve(h,normal@b)
    before=float(np.mean(np.abs(b[test])))
    after=float(np.mean(np.abs((b-a@fit)[test])))
    log.update(wall_axis='xy'[axis],wall_m=wall,inliers=len(ids),
               held_out_before_m=before,held_out_after_m=after,
               tangent='Unobservable. Nominal staging prior retained.',
               fit_se_normal_yaw=(.030*np.sqrt(np.diag(np.linalg.inv(h)))).tolist(),
               uncertainty_note='Conditional on independent laser noise and correct wall identity.')
    if abs(fit[0])>.10 or abs(fit[1])>.025 or after>.040 or after>=before:
        return q,log
    q[axis]+=fit[0]
    q[2]+=fit[1]
    log.update(method='S300 wall prior then continuous wheel odometry',
               applied=True,launch_estimate=q.tolist())
    return q,log


def _nearest_azimuth(a,theta):
    """Use the stored seam gap. A stride need not divide one native turn."""
    phase=(theta-a[0])%(2*np.pi)+a[0]
    i=np.searchsorted(a,phase,side='right').clip(1,len(a))
    upper=np.where(i==len(a),a[0]+2*np.pi,a[i%len(a)])
    return np.where(upper-phase<phase-a[i-1],i%len(a),i-1)


def _pass_through(p,obs):
    """Test positive beam traversal near voxel centers, short of the hit."""
    local = (p-obs['origin']) @ obs['rotation']
    distance = np.linalg.norm(local,axis=1)
    theta = np.arctan2(local[:,1],local[:,0])
    phi = np.arctan2(local[:,2],np.hypot(local[:,0],local[:,1]))
    a,e = obs['azimuth'],obs['elevation']
    ia = _nearest_azimuth(a,theta)
    ie = np.clip(np.rint((phi-e[0])/(e[1]-e[0])).astype(int),0,len(e)-1)
    # A neighboring beam can traverse the same voxel after a dropout.
    # A short central return still blocks projection through an observed surface.
    outside = (phi < e[0]) | (phi > e[-1])
    center = obs["ranges"][ia,ie]
    blocked = outside | (np.isfinite(center) & (center <= distance+.06))
    passed = np.zeros(len(p), bool)
    for da,de in ((0,0),(1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
        check = np.flatnonzero(~(passed|blocked))
        if not len(check):
            break
        az,el = (ia[check]+da)%len(a), np.clip(ie[check]+de,0,len(e)-1)
        rays = np.column_stack((np.cos(e[el])*np.cos(a[az]), np.cos(e[el])*np.sin(a[az]), np.sin(e[el])))
        measured = obs["ranges"][az,el]
        d = distance[check]
        passed[check] = (np.isfinite(measured) & (measured>d+.06) &
                         (np.linalg.norm(local[check]-rays*d[:,None],axis=1)<.099))
    return passed


class Corridor:
    """Recompute the executable route horizon from positive local measurements."""
    def __init__(self, p, free, idx):
        self.missing = p[~free]
        self.votes = np.zeros(len(self.missing),int)
        self.nodes = np.full(len(p),len(idx))
        indices = idx[:,:,None]*4+np.arange(4)
        np.minimum.at(self.nodes,indices,np.arange(len(idx))[:,None,None])
        self.nodes = self.nodes[~free]
        self.length = len(idx)
        self.limit = int(self.nodes.min(initial=self.length))
        self.history = []

    def update(self, estimate, rotation, observations, time):
        if self.limit==self.length:
            return
        pending = np.flatnonzero((self.votes<2)&(self.nodes<self.limit+18))
        local = self.missing[pending].copy()
        local[:,:2] = (local[:,:2]-estimate[:2])@rotation
        if np.linalg.norm(local[:,:2],axis=1).min()>5:
            return
        passing = np.zeros(len(local),bool)
        for origin, hits in observations:
            if not len(hits):
                continue
            v = local-origin
            depth = np.linalg.norm(v,axis=1)
            delta = hits-origin
            measured = np.linalg.norm(delta,axis=1)
            rays = delta/measured[:,None]
            gap, ray = cKDTree(rays).query(v/np.maximum(depth[:,None],1e-8))
            # Ignore misses. A measured ray must actually pass the sample.
            passing |= ((depth>.25)&(gap*depth<.075)&(measured[ray]>depth+.15))
        self.votes[pending[passing]] += 1
        old = self.limit
        self.limit = int(self.nodes[self.votes<2].min(initial=self.length))
        if self.limit>old:
            self.history.append(dict(time=round(time,4),previous=old,clear_prefix_nodes=self.limit))


def check_prefix(out, path, *, state=None):
    """Check a disk at every waypoint. Conservative catalog footprint plus margin."""
    paths = evidence_files(out)
    files = [p for p in paths if p.is_file()]
    if not files:
        return 0, {'sources':[], 'reason':'no positive range evidence'}
    # The route uses a 20 cm lattice. Pad each disc for moves between centers.
    offsets = np.arange(-5,6)
    stencil = np.stack(np.meshgrid(offsets,offsets),axis=-1).reshape(-1,2)
    stencil = stencil[np.linalg.norm(stencil,axis=1)*PITCH <= HALF+.16]
    centers = np.rint(np.asarray(path)/PITCH).astype(int)
    cells = (centers[:,None,:]+stencil).reshape(-1,2)
    points,idx = np.unique(cells,axis=0,return_inverse=True)
    idx = idx.reshape(len(path),len(stencil))
    levels = np.array([.10,.30,.50,.70])
    p = np.column_stack([np.repeat(points*PITCH,len(levels),axis=0), np.tile(levels,len(points))])
    free,used = fixed_support(files,p)
    complete = free.reshape(-1,len(levels)).all(axis=1)[idx].all(axis=1)
    blocked = np.flatnonzero(~complete)
    stop = int(blocked[0]) if len(blocked) else len(path)
    if state is not None:
        state.append(Corridor(p,free,idx))
    return stop, dict(sources=used,clear_prefix_nodes=stop,voxel_m=PITCH,
                      reason='partial ray support' if len(blocked) else 'sampled corridor observed',
                      limitation='Discrete beam traversal cannot exclude sub-voxel hazards.')

def fixed_support(files, p):
    free = np.zeros(len(p),bool)
    used = []
    for file in files:
        pending = np.flatnonzero(~free)
        if not len(pending):
            break
        with np.load(file,allow_pickle=False) as z:
            obs = {k:z[k] for k in ('origin','rotation','azimuth','elevation','ranges')}
            native_index='full_azimuth' in z and 'full_elevation' in z and 'index_stride' in z
            if native_index:
                stride=int(z['index_stride'])
                full=z['full_azimuth']
                pick=slice(stride//2,None,stride)
                if (stride<1 or full.ndim!=1 or len(full)<2 or
                        not np.allclose(np.diff(full),2*np.pi/len(full),rtol=0,atol=1.e-8) or
                        not np.array_equal(full[pick],obs['azimuth']) or
                        not np.array_equal(z['full_elevation'][pick],obs['elevation'])):
                    raise ValueError('Invalid native navigation subset')
        a,e = obs['azimuth'],obs['elevation']
        if (a.ndim!=1 or e.ndim!=1 or len(a)<2 or len(e)<2 or
                not np.isfinite(a).all() or not np.isfinite(e).all() or
                a[1]<=a[0] or e[1]<=e[0] or
                (not native_index and abs((a[1]-a[0])*len(a)-2*np.pi)>1e-4) or
                obs['ranges'].shape!=(len(a),len(e)) or
                obs['origin'].shape!=(3,) or obs['rotation'].shape!=(3,3) or
                not np.isfinite(obs['origin']).all() or
                np.linalg.det(obs['rotation'])<.999 or
                not np.allclose(obs['rotation'].T@obs['rotation'],np.eye(3),atol=.001) or
                not np.allclose(np.diff(a),a[1]-a[0],atol=1e-6) or
                not np.allclose(np.diff(e),e[1]-e[0],atol=1e-6)):
            raise ValueError('Invalid navigation evidence grid')
        for i in range(0,len(pending),32768):
            batch = pending[i:i+32768]
            free[batch] = _pass_through(p[batch],obs)
        del obs
        used.append(file.stem)
    return free,used


class StaticSupport:
    """Accumulate a bounded navigation index from consecutive measured azimuth tiles.

    Origin and rotation must be the station registration estimates. The full
    azimuth and elevation rasters still belong to the measurement engine.
    Only nearby native evidence for a 20 cm navigation grid is indexed here.
    """
    def __init__(self):
        from threading import Lock
        self.lock=Lock()
        self.mask=np.zeros((400,360,4),np.uint32)
        self.stations={}
        self.cache={}

    def add(self,sid,origin,rotation,azimuth,elevation,ranges):
        sid=int(sid)
        o=np.asarray(origin,dtype=float)
        r=np.asarray(rotation,dtype=float)
        a=np.asarray(azimuth,dtype=float)
        e=np.asarray(elevation,dtype=float)
        z=np.asarray(ranges)
        if (o.shape!=(3,) or r.shape!=(3,3) or
            not np.all(np.isfinite(o)) or not np.allclose(r.T@r,np.eye(3),atol=.001)
            or np.linalg.det(r)<.999 or a.ndim!=1 or e.ndim!=1 or
            len(a)<1 or len(e)<2 or z.shape!=(len(a),len(e)) or
            not np.all(np.isfinite(a)) or not np.all(np.isfinite(e))):
            raise ValueError('Expected measured station tile with estimated pose')
        pitch=float(np.median(np.diff(e)))
        if (pitch<=0 or not np.allclose(np.diff(a),pitch,atol=1e-6)
                or not np.allclose(np.diff(e),pitch,atol=1e-6)):
            raise ValueError('Nonuniform measured tile')
        n=round(2*np.pi/pitch)
        with self.lock:
            if sid not in self.stations:
                checked_ids([*self.stations,sid])
                self.stations[sid]=dict(first=float(a[0]),n=n,origin=o.copy(),rotation=r.copy(),
                                         elevation=e.copy(),columns=0)
                # Stable sorted index makes each tile O(relevant samples).
                allidx=np.arange(self.mask.size,dtype=np.int32)
                world=np.empty((len(allidx),3))
                world[:,0]=(allidx//1440)*PITCH-40
                world[:,1]=((allidx//4)%360)*PITCH-36
                world[:,2]=(allidx%4)*PITCH+.10
                local=(world-o)@r
                phi=np.arctan2(local[:,2],np.hypot(local[:,0],local[:,1]))
                valid=(phi>=e[0])&(phi<=e[-1])
                col=np.rint(((np.arctan2(local[:,1],local[:,0])-a[0])%(2*np.pi))/pitch).astype(np.int32)%n
                ids=allidx[valid]
                ids=ids[np.argsort(col[ids],kind='stable')]
                self.cache[sid]=(col[ids],ids,local[ids])
            info=self.stations[sid]
            first=info['columns']
            if (first+len(a)>n or info['n']!=n or
                abs(a[0]-info['first']-first*2*np.pi/n)>1.e-5 or
                not np.allclose(o,info['origin']) or not np.allclose(r,info['rotation'])
                or not np.allclose(e,info['elevation'])):
                raise ValueError('Expected ordered non-overlapping tiles from one estimated pose')
            cols,indices,local=self.cache[sid]
            begin,end=np.searchsorted(cols,[first,first+len(a)])
            for i in range(begin,end,32768):
                stop=min(i+32768,end)
                ids=indices[i:stop]
                points=local[i:stop]
                col=cols[i:stop]-first
                phi=np.arctan2(points[:,2],np.hypot(points[:,0],points[:,1]))
                row=np.rint((phi-e[0])/pitch).astype(int).clip(0,len(e)-1)
                distance=np.linalg.norm(points,axis=1)
                depth=z[col,row]
                blocked=np.isfinite(depth)&(depth<=distance+.06)
                passed=np.zeros(len(ids),bool)
                for shift in (0,-1,1):
                    v=(row+shift).clip(0,len(e)-1)
                    measured=z[col,v]
                    t=np.cos(e[v])
                    unit=np.column_stack([t*np.cos(a[col]),t*np.sin(a[col]),np.sin(e[v])])
                    passed|=(np.isfinite(measured)&(measured>distance+.06)&
                             (np.linalg.norm(points-distance[:,None]*unit,axis=1)<.099))
                self.mask.ravel()[ids[passed & ~blocked]] |= np.uint32(1<<(sid-1))
            info['columns']+=len(a)
            if info['columns']==n:
                del self.cache[sid]

    def save(self,out_dir):
        from pathlib import Path
        if self.cache or not self.stations:
            raise ValueError('Incomplete measured azimuth support')
        folder=Path(out_dir)/'evidence'
        folder.mkdir(exist_ok=True,parents=True)
        dest=folder/'mobile_support.npz'
        ids=checked_ids(self.stations)
        with dest.with_suffix('.tmp').open('wb') as handle:
            np.savez(handle,mask=self.mask,sids=ids,pitch_m=PITCH,
                     columns=[self.stations[s]['columns'] for s in ids],
                     rows=[len(self.stations[s]['elevation']) for s in ids],
                     origins=[self.stations[s]['origin'] for s in ids])
        dest.with_suffix('.tmp').replace(dest)
        return dest
