"""Joint odometric trajectory fit to measured static returns, without a scene."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve

from .mobile_scan_registration import world,deproject
from .mobile_scan_sensor import W


def quality(pixels,depth,dense):
    """Leave-center-out local depth consensus. Only select actual measured pixels."""
    n = len(depth)
    reason = np.zeros(n,np.uint8)
    if n<8:
        return reason+1
    ij = np.column_stack(np.divmod(pixels,W))
    tree = cKDTree(ij)
    k = min(25 if dense else 9,n)
    z = depth.astype(float)
    for start in range(0,n,32768):
        sl=slice(start,start+32768)
        dist,idx = tree.query(ij[sl],k=k)
        nearby = z[idx[:,1:]]
        center = np.median(nearby,axis=1)
        mad = np.median(np.abs(nearby-center[:,None]),axis=1)
        sigma = np.maximum(3.,.02*center)
        reason[sl][np.abs(z[sl]-center) > sigma*(.44 if dense else 1.3)] = 2
        reason[sl][mad>sigma*(1.3 if dense else 2.5)] = 3
        reason[sl][dist[:,min(6,k-1)]>(25 if dense else 80)] = 1
    return reason


class Overlap:
    """Frozen fixed candidates. Withhold every fifth fixed return by global index."""
    def __init__(self, xyz, tree, q, local, *, search_limit=None):
        self.local = local
        self.dense = len(local)>2000
        self.tree = cKDTree(local)
        center = local.mean(0)
        radius = np.linalg.norm(local-center,axis=1).max()+.28
        ids = np.asarray(sorted(tree.query_ball_point(world(center,q),radius)),int)
        if search_limit and len(ids)>search_limit:
            # Search index only. Preserve global IDs for a disjoint validation set.
            ids=ids[np.linspace(0,len(ids)-1,search_limit,dtype=int)]
        dist = self.tree.query(self.to_local(xyz[ids],q),distance_upper_bound=.24)[0]
        ids = ids[dist<.24]
        if len(ids)>1200:
            ids = ids[::int(np.ceil(len(ids)/1200))]
        self.fixed = xyz[ids]
        self.test = ids%5==0

    @staticmethod
    def to_local(xyz,q):
        return world(xyz-[q[0],q[1],0],(0.,0.,-q[2]))

    def match(self,q,level):
        # Coarse then fine scales reduce bias at edges and curved surfaces.
        target = self.to_local(self.fixed,q)
        k = (220,125,75)[level] if self.dense else (20,14,10)[level]
        d,j = self.tree.query(target,k=k,distance_upper_bound=(.31,.24,.18)[level])
        # Incomplete neighborhoods are rejected below by d[:,-1].
        j[j==len(self.local)]=0
        p = self.local[j]
        mean = np.mean(p,axis=1)
        x = p-mean[:,None,:]
        vals,vec = np.linalg.eigh(x.transpose(0,2,1)@x)
        normal = vec[:,:,0]
        err = np.sum((target-mean)*normal,axis=1)
        ratio = vals[:,0]/np.maximum(vals[:,1],1.e-9)
        ok = ((d[:,0]<( .22,.14,.09)[level]) & (d[:,-1] < (.31,.24,.18)[level]) &
              (vals[:,1]>1.e-5) & (ratio<.55))
        arm = world(target,(0.,0.,q[2]))
        n = world(normal,(0.,0.,q[2]))
        a = np.column_stack((n[:,:2],arm[:,0]*n[:,1]-arm[:,1]*n[:,0]))
        # Leave flat, richly measured regions influential in the fine pass.
        conf = np.clip(1.-ratio/.60,.12,1.)
        return a,err,ok,conf

    def audit(self,q):
        _,e,ok,_ = self.match(q,1)
        # Unmatched returns have a fixed cost so withdrawing support cannot win.
        return np.where(ok,np.minimum(np.abs(e),.09),.09)[self.test]


def build_system(poses,ts):
    """Block tridiagonal encoder constraints. Global priors bound weak axes."""
    n = len(ts)
    mat = np.zeros((n,3,3))
    mat[:] = np.diag(1/np.square([.16,.16,.025]))
    rows,cols,values = [],[],[]
    for i in range(n-1):
        delta = poses[i+1,:2]-poses[i,:2]
        dt = min(30.,max(.1,ts[i+1]-ts[i]))
        distance = np.linalg.norm(delta)
        # A small heading offset rotates the relative odometric translation.
        link = np.eye(3)
        link[0,2],link[1,2] = -delta[1],delta[0]
        sig = .0035*np.sqrt(dt)+.008*distance
        yaw = .002*np.sqrt(dt)+.003*distance
        precision = np.diag(1/np.square([sig,sig,yaw]))
        mat[i] += link.T@precision@link
        mat[i+1] += precision
        block = -link.T@precision
        for r,c in zip(*np.nonzero(block)):
            a,b = 3*i+r,3*i+3+c
            rows.extend([a,b])
            cols.extend([b,a])
            values.extend([block[r,c]]*2)
    return mat,rows,cols,values


def solve(odom,ts,overlaps):
    prior,rows,cols,values = build_system(odom,ts)
    size = odom.size
    def matrix(blocks):
        idx = np.arange(size).reshape(-1,3)
        rr = np.repeat(idx,3,axis=1).ravel()
        cc = np.tile(idx,(1,3)).ravel()
        return coo_matrix((np.r_[blocks.ravel(),values],(np.r_[rr,rows].astype(int),
                          np.r_[cc,cols].astype(int))),shape=(size,size)).tocsr()
    q = odom.copy()
    info = [dict(anchors=0) for _ in q]
    regularizer = matrix(prior)
    for level,iterations,scale in ((0,7,.070),(1,6,.034),(2,5,.016)):
        for _ in range(iterations):
            h = prior.copy()
            rhs = -(regularizer@(q-odom).ravel()).reshape(q.shape)
            for i,overlap in enumerate(overlaps):
                if overlap is None:
                    continue
                a,r,g,c = overlap.match(q[i],level)
                ok = g & ~overlap.test & (np.abs(r)<3*scale)
                anchors = int(ok.sum())
                info[i]['anchors'] = anchors
                if anchors<8:
                    continue
                a,r = a[ok],r[ok]
                # No update in poorly observed singular directions.
                weights = c[ok]/(1+(r/scale)**2)
                weights /= (.015 if overlap.dense else .045)**2
                weights *= min(1.,160/anchors)
                normal = (a.T*weights)@a
                eig,vec = np.linalg.eigh(normal)
                observed = eig>max(100.,eig[-1]*.003)
                info[i]['rank'] = int(observed.sum())
                basis = vec[:,observed]
                h[i] += (basis*eig[observed])@basis.T
                rhs[i] += basis@(basis.T@(a.T@(weights*r)))
            step = spsolve(matrix(h),rhs.ravel()).reshape(q.shape)
            q += step
            if np.max(np.abs(step))<.0003:
                break
    return q,info


def refine(fixed,frames,pixels,depths,*,windows=False):
    """Return estimates and diagnostics. No measurement is moved in sensor space."""
    xyz = fixed[fixed[:,2]<2.4].astype(float)
    tree = cKDTree(xyz)
    indices = [i for i,p in enumerate(pixels) if len(p)]
    def overlap(i):
        f = frames[i]
        p = deproject(pixels[i],depths[i])
        op = Overlap(xyz,tree,np.asarray(f['odometry']),p,
                     search_limit=8192 if windows else None) if len(p)>=40 else None
        return op if op and len(op.fixed)>=15 else None
    if not indices:
        return dict(accepted=False,reason='no depth measurements')
    q = np.array([frames[i]['odometry'] for i in indices],float)
    ts = np.array([frames[i]['t'] for i in indices])
    if windows:
        from .mobile_scan_windows import window_fit
        return window_fit(frames,indices,q,ts,overlap,lambda i:deproject(pixels[i],depths[i]))
    overlaps=[overlap(i) for i in indices]
    fitted,infos = solve(q,ts,overlaps)
    before,after = [],[]
    for j,op in enumerate(overlaps):
        if op is None:
            continue
        before.extend(op.audit(q[j]))
        after.extend(op.audit(fitted[j]))
    bounded = (np.linalg.norm((fitted-q)[:,:2],axis=1).max()<.25 and
               np.abs((fitted-q)[:,2]).max()<.055)
    accepted = bool(bounded and len(before)>=10 and np.mean(after)<.98*np.mean(before))
    for j,i in enumerate(indices):
        f = frames[i]
        f['estimate'] = (fitted if accepted else q)[j].tolist()
        f['registration'] = dict(infos[j],method='joint planar ICP' if accepted else 'odometry')
    return dict(accepted=accepted,held_out=len(before),bounded=bool(bounded),
                before_m=float(np.mean(before)) if before else None,
                after_m=float(np.mean(after)) if after else None)
