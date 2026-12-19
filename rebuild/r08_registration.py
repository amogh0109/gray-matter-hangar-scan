"""Registration uses fixed measured XYZ, encoder/odometry prior and measured depths only."""
import hashlib
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.ndimage import maximum_filter,minimum_filter
from .mobile_gaps import _measured_rows
from .r08_optical import local,W,H


class ReferenceBuilder:
    """Consume the planner's ordered measured chunks without a second projection."""
    def __init__(self,folder):
        from .r08_compact import load,header
        self.folder=Path(folder).resolve()
        self.manifest=hashlib.sha256((self.folder/'run.json').read_bytes()).digest()
        report=load(self.folder)
        self.n=report['points']
        if self.n<=0:
            raise ValueError('Empty calibrated cloud')
        self.spans=[s for group in report['passes'] for s in group['stations'] if s['points']]
        self.stride=(self.n+11999999)//12000000
        self.index=np.empty(((self.n+self.stride-1)//self.stride,3),'<f4')
        self.i=self.written=self.cursor=0
        self.digest=hashlib.sha256(header(self.n))
        self.station=hashlib.sha256()

    def add(self,tile):
        p=np.asarray(tile)
        if (self.index is None or self.i>=len(self.spans) or p.dtype!=np.dtype('<f4') or
                p.ndim!=2 or p.shape[1]!=3 or not len(p) or not p.flags.c_contiguous or
                not np.isfinite(p).all()):
            raise ValueError('Require ordered measured float32 XYZ chunks')
        s=self.spans[self.i]
        end=s['offset']+s['points']
        if self.cursor<s['offset'] or self.cursor+len(p)>end:
            raise ValueError('Unexpected measured station boundaries')
        self.digest.update(p)
        self.station.update(p)
        part=p[-self.cursor%self.stride::self.stride]
        self.index[self.written:self.written+len(part)]=part
        self.written+=len(part)
        self.cursor+=len(p)
        if self.cursor==end:
            if self.station.hexdigest()!=s['xyz_sha256']:
                raise ValueError('Registration input differs from the station seal')
            self.i+=1
            self.station=hashlib.sha256()

    def finish(self):
        from .r08_compact import header
        if (self.index is None or self.cursor!=self.n or self.i!=len(self.spans) or
                self.written!=len(self.index)):
            raise ValueError('Incomplete reference stream')
        result=Reference.__new__(Reference)
        result.compact=True
        result.n=self.n
        result.sha=self.digest.hexdigest()
        result.offset=len(header(self.n))
        result.index=self.index[np.argsort(self.index[:,0])]
        result.index.flags.writeable=False
        self.index=None
        result.folder=self.folder
        result.manifest=self.manifest
        result.signature=result._signature()
        result.validate(self.folder)
        return result


class Reference:
    """Deterministic measured-point index. All measurements remain in the output."""
    def __init__(self,path):
        path=Path(path)
        self.compact=not path.exists()
        if self.compact:
            from .r08_compact import iter_xyz
            builder=ReferenceBuilder(path.parent)
            for tile in iter_xyz(path.parent,chunk=250000):
                builder.add(tile)
            self.__dict__.update(builder.finish().__dict__)
            return
        else:
            self.n,self.offset=_measured_rows(path)
            def physical():
                with path.open('rb') as f:
                    f.seek(self.offset)
                    for i in range(0,self.n,500000):
                        count=min(self.n-i,500000)
                        yield np.fromfile(f,dtype='<f4',count=count*3).reshape(count,3)
            with path.open('rb') as f:
                prefix=f.read(self.offset)
            data=physical()
        if not self.n:
            raise ValueError('Empty fixed cloud')
        stride=max(1,(self.n+11999999)//12000000)
        self.index=np.empty(((self.n+stride-1)//stride,3),'<f4')
        written=0
        digest=hashlib.sha256(prefix)
        cursor=0
        for p in data:
            if not np.isfinite(p).all():
                raise ValueError('Invalid fixed measurement')
            digest.update(p)
            subset=p[-cursor%stride::stride]
            self.index[written:written+len(subset)]=subset
            written+=len(subset)
            cursor+=len(p)
        if cursor!=self.n or written!=len(self.index):
            raise ValueError('Index count')
        self.sha=digest.hexdigest()
        order=np.argsort(self.index[:,0])
        self.index=self.index[order]

    def _signature(self):
        return (self.n,self.offset,self.sha,hashlib.sha256(self.index).digest())

    def validate(self,folder):
        if (not self.compact or Path(folder).resolve()!=self.folder or self.index.flags.writeable or
                self.manifest!=hashlib.sha256((self.folder/'run.json').read_bytes()).digest() or
                self.signature!=self._signature()):
            raise ValueError('Changed measured registration index or manifest')

    def patch(self,world,radius):
        lo=world.min(0)-radius
        hi=world.max(0)+radius
        a,b=np.searchsorted(self.index[:,0],[lo[0]-.001,hi[0]+.001])
        p=self.index[a:b]
        p=p[((p>=lo)&(p<=hi)).all(1)]
        if len(p)>180000:
            p=p[::(len(p)+179999)//180000]
        return p.astype(float)


def apply(local_points,T):
    return local_points@T[:3,:3].T+T[:3,3]


def stable_pixels(image):
    if image.shape!=(H,W):
        raise ValueError('Expected native image')
    # Reject isolated and discontinuous returns without filling holes or averaging depth.
    hi=maximum_filter(image,3)
    lo=minimum_filter(np.where(image>0,image,np.inf),3)
    good=(image>0)&(hi-lo<.012+.008*image)
    support=sum(np.roll(good,k,axis=a).astype(np.uint8) for a in (0,1) for k in (-1,1))
    good[:1]=False
    good[-1:]=False
    good[:,[0,-1]]=False
    return np.flatnonzero(good&(support>=3)).astype('<u4')


def align(source,reference,T,sigma_t,sigma_r):
    """Prior-constrained robust point-to-plane ICP with blocked held-out observations."""
    info=dict(accepted=False,reason='insufficient measured overlap',training=0,holdout=0)
    if len(source)<256:
        return T,info
    if len(source)>24000:
        source=source[np.linspace(0,len(source)-1,24000,dtype=int)]
    center=T[:3,3]
    p=source@T[:3,:3].T
    gap=min(.18,max(.035,3*(sigma_t+2*sigma_r)))
    dest=reference.patch(p+center,gap+.08)
    if len(dest)<100:
        return T,info
    tree=cKDTree(dest)
    # Estimate normals only from measured neighbours. Weakly constrained axes
    # retain encoder uncertainty through the prior and posterior covariance.
    adj=tree.query(dest,k=12)[1]
    block=dest[adj]
    delta=block-block.mean(axis=1,keepdims=True)
    vals,vectors=np.linalg.eigh(delta.transpose(0,2,1)@delta/12)
    valid=(vals[:,1]>1e-9)&(vals[:,0]<.22*vals[:,1])&(vals[:,2]<.0064)
    if valid.sum()<100:
        return T,info
    dest=dest[valid]
    normals=vectors[valid,:,0]
    tree=cKDTree(dest)
    # Hold out independent 50 mm camera cells before fitting.
    cells=np.floor(source/.05).astype(np.int64)
    reserved=(cells@np.array([19,31,7]))%5==0
    fit=p[~reserved]
    test=p[reserved]
    info.update(training=len(fit),holdout=len(test),fixed_patch=len(dest))
    if len(test)<48 or len(fit)<160:
        return T,info
    prior=np.maximum([sigma_t]*3+[sigma_r]*3,1e-7)
    adjust=np.eye(3)
    shift=np.zeros(3)

    def residual(v,gate):
        q=v@adjust.T
        world=q+center+shift
        d,k=tree.query(world,distance_upper_bound=gate)
        keep=np.isfinite(d)
        x=world[keep]-dest[k[keep]]
        nor=normals[k[keep]]
        return np.einsum('ij,ij->i',x,nor),np.column_stack((nor,np.cross(q[keep],nor))),keep

    d0,_,hold=residual(test,gap)
    if len(d0)<48:
        return T,info
    for gate in np.linspace(gap,max(.028,min(.055,gap)),8):
        e,J,used=residual(fit,gate)
        if len(e)<120:
            return T,info
        scale=np.clip(np.median(abs(e))*1.48,.002,.02)
        weight=1/(1+(e/(2*scale))**2)
        # Bound independent-equivalent sample count for correlated neighbours.
        weight*=min(1,250/len(e))/scale**2
        hessian=J.T@(J*weight[:,None])+np.diag(prior**-2)
        state=np.r_[shift,Rotation.from_matrix(adjust).as_rotvec()]
        step=np.linalg.solve(hessian,-J.T@(weight*e)-state/prior**2)
        shift+=step[:3]
        adjust=Rotation.from_rotvec(step[3:]).as_matrix()@adjust
    after,_,still=residual(test[hold],gap)
    # Keep the original holdout denominator, penalizing disappearing correspondences.
    loss=np.full(len(d0),gap)
    loss[still]=abs(after)
    post=np.sqrt(np.diag(np.linalg.inv(hessian)))
    delta_r=float(Rotation.from_matrix(adjust).magnitude())
    median=float(np.median(loss))
    initial=float(np.median(abs(d0)))
    info.update(holdout_overlap=len(d0)/len(test),held_before_mm=initial*1000,
                held_after_mm=median*1000,held_p90_mm=float(np.percentile(loss,90)*1000),
                translation_m=float(np.linalg.norm(shift)),rotation_rad=delta_r,
                posterior_std=post.tolist(),normal_rank=int(np.linalg.matrix_rank(J,tol=.01)))
    if np.linalg.norm(shift)>min(.18,3*sigma_t) or delta_r>min(.09,3*sigma_r):
        info['reason']='correction exceeds motion prior'
    elif len(d0)<.12*len(test) or np.mean(still)<.8:
        info['reason']='insufficient independent overlap'
    elif median>.006 or median>initial+.00025 or np.percentile(loss,90)>.02:
        info['reason']='held-out measurement disagreement'
    elif max(post[:3])>.012 or max(post[3:])>.009:
        info['reason']='poorly constrained residual pose'
    else:
        result=T.copy()
        result[:3,:3]=adjust@T[:3,:3]
        result[:3,3]=center+shift
        info.update(accepted=True,reason='validated measured overlap')
        return result,info
    return T,info


def inside(p,eyes,margin):
    from research.industrial.p40_gst_checks import keep_measured
    keep=((abs(p[:,0])<39.94)&(abs(p[:,1])<35.94)&(p[:,2]>.055)&
          (p[:,2]<30.94)&~((p[:,0]>35.15)&(p[:,1]>23.75)))
    if len(eyes) and keep.any():
        keep[keep]=keep_measured(p[keep],eyes,margin+.04)
    return keep
