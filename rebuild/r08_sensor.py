"""Stopped MR130 observations to validated, traceable measured XYZ."""
from pathlib import Path
import hashlib
import json
import shutil
import time
import numpy as np
from .r08_optical import Exposure,CFG,CONFIG,CAL,local
from .r08_registration import Reference,align,inside,stable_pixels,apply
from .r08_fixed import header


def digest(path):
    with Path(path).open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()


def commit(path,record):
    tmp=path.with_suffix('.json.part')
    with tmp.open('x',encoding='utf8') as f:
        json.dump(record,f,allow_nan=False,indent=2)
    tmp.rename(path)


def save_array(path,data):
    with path.open('xb') as f:
        np.save(f,data,allow_pickle=False)
    return digest(path)


def check_prior(T,sigma_t,sigma_r):
    if (T.shape!=(4,4) or not np.isfinite(T).all() or not np.allclose(T[3],[0,0,0,1])
            or not np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=1e-6)
            or np.linalg.det(T[:3,:3])<.99999 or
            not np.isfinite([sigma_t,sigma_r]).all() or min(sigma_t,sigma_r)<=0):
        raise ValueError('Measured optical transform and positive finite uncertainties required')


def recover(pixel,image,T):
    return apply(local(pixel,image.ravel()[pixel]),T).astype('<f4')


class MR130:
    def __init__(self,model,data,out_dir,site='mr130_optical',*,seed=1808,backend='mujoco',reference=None,indexed=False):
        self.out=Path(out_dir)
        self.files=self.out/'mr130'
        self.frames=[]
        self.closed=None
        self.seed=seed
        if backend=='mujoco_warp':
            from .r08_wrist_mjwarp import Exposure as GPUExposure
            self.camera=GPUExposure(model,data,site,seed,backend,device='cuda:0')
        else:
            self.camera=Exposure(model,data,site,seed,backend)
        self.last_world_xyz=np.empty((0,3),'<f4')
        self.total=0
        self.last=-np.inf
        self.part=self.out/'mobile.ply.part'
        if any((self.out/name).exists() for name in ('mr130','mobile.ply','mobile.ply.part','fusion.json')):
            raise FileExistsError('MR130 requires unused mobile output slots')
        report=json.loads((self.out/'run.json').read_text(encoding='utf8'))
        self.eyes=np.asarray([p['xyz'] for p in report['stations']],float).reshape(-1,3)
        self.margin=report.get('acquisition',{}).get('fixture_margin_m',.015)
        if reference is not None:
            if type(reference) is not Reference or not report.get('compact'):
                raise ValueError('Require a validated compact measured index')
            reference.validate(self.out)
        self.reference=reference if reference is not None else Reference(self.out/'scan.ply')
        if self.reference.n!=report['points']:
            raise ValueError('Inconsistent measured fixed count')
        self.indexed=indexed
        if indexed:
            from .r08_pixels import paired
            if not report.get('compact') or not self.reference.compact:
                raise ValueError('Indexed wrist storage requires a compact fixed reference')
            self.ids_folder=paired(self.out)
            self.ids_folder.mkdir()
        self.files.mkdir()
        if not indexed:
            with self.part.open('xb') as f:
                f.write(header(0))

    def capture(self,t,estimated_world_T_camera,settled_s=0.,uncertainty_m=None,uncertainty_rad=None):
        if self.closed:
            raise RuntimeError('Closed MR130 acquisition')
        t=float(t)
        if not np.isfinite([t,settled_s]).all() or t<0 or t-self.last<CFG['capture_allowance_s']-1e-6:
            raise ValueError('Invalid or overlapping stop')
        prior=np.asarray(estimated_world_T_camera,float).copy()
        sigma_t,sigma_r=float(uncertainty_m),float(uncertainty_rad)
        check_prior(prior,sigma_t,sigma_r)
        self.last_world_xyz=np.empty((0,3),'<f4')
        if settled_s+1e-6<CFG['settle_allowance_s']:
            return dict(t=t,accepted=False,points=0,reason='hold until stationary',
                        estimated_world_T_camera=prior.tolist())
        if shutil.disk_usage(self.out).free<4*1024**3+120_000_000:
            raise OSError('Preserve disk reserve before a full MR130 exposure')
        if self.indexed:
            from .r08_pixels import FLOOR,FRAME_BOUND,CACHE_RESERVE
            if (shutil.disk_usage(self.out).free<=FLOOR+FRAME_BOUND+75_000_000 or
                    shutil.disk_usage(self.ids_folder).free<=FLOOR+FRAME_BOUND+CACHE_RESERVE):
                raise OSError('Preserve both volumes before recording native pixels')
        tic=time.monotonic()
        image,ledger=self.camera.full()
        self.last=t
        stem=self.files/f'{len(self.frames):05d}'
        depth_path=stem.with_suffix('.z.npy')
        image_hash=save_array(depth_path,image)
        candidates=stable_pixels(image)
        p=candidates[::max(1,len(candidates)//45000)]
        source=local(p,image.ravel()[p])
        source=source[inside(apply(source,prior),self.eyes,self.margin)]
        T,gate=align(source,self.reference,prior,sigma_t,sigma_r)
        selected=np.empty(0,dtype='<u4')
        if gate['accepted']:
            chunks=[]
            for start in range(0,len(candidates),150000):
                pixels=candidates[start:start+150000]
                world=recover(pixels,image,T)
                chunks.append(pixels[inside(world,self.eyes,self.margin)])
            selected=np.concatenate(chunks)
            if not len(selected):
                gate.update(accepted=False,reason='no foreground after structure masks')
            else:
                self.last_world_xyz=np.empty((len(selected),3),'<f4')
                for start in range(0,len(selected),150000):
                    block=slice(start,start+150000)
                    self.last_world_xyz[block]=recover(selected[block],image,T)
        ids_path=stem.with_suffix('.pixels.npy')
        if self.indexed:
            ids_path=self.ids_folder/ids_path.name
        ids_hash=save_array(ids_path,selected)
        if not self.indexed:
            with self.part.open('ab') as f:
                f.write(self.last_world_xyz)
        entry=dict(t=t,settled_s=float(settled_s),points=len(selected),offset=self.total,
                   estimated_world_T_camera=T.tolist(),prior=prior.tolist(),uncertainty_m=sigma_t,
                   uncertainty_rad=sigma_r,stable_pixels=len(candidates),depth=depth_path.name,
                   depth_sha256=image_hash,pixels=ids_path.name,pixels_sha256=ids_hash,
                   xyz_sha256=hashlib.sha256(self.last_world_xyz).hexdigest(),
                   wall_s=time.monotonic()-tic,**ledger,**gate)
        if self.indexed:
            entry['pixel_volume']='paired'
        commit(stem.with_suffix('.json'),entry)
        self.frames.append(entry)
        self.total+=len(selected)
        return entry

    def close(self,*,merge=True,merged_path=None):
        from . import split_storage as split
        if self.closed is not None:
            return self.closed
        fixed=self.out/'scan.ply'
        mobile=self.out/'mobile.ply'
        if self.indexed:
            from .r08_pixels import MODE,Mobile
            if merge or merged_path is not None or self.part.exists() or mobile.exists():
                raise ValueError('Indexed frames require the compact stream sealer')
        elif self.part.exists():
            if self.part.stat().st_size!=len(header(0))+12*self.total:
                raise ValueError('Partial mobile evidence')
            with self.part.open('r+b') as f:
                f.write(header(self.total))
            self.part.rename(mobile)
        n=self.total+self.reference.n
        wrist_sha=Mobile(self.out,self.frames,self.total).digest() if self.indexed else digest(mobile)
        sha={'mobile.ply':wrist_sha,'scan.ply':self.reference.sha}
        streaming=bool(self.indexed)
        if merge and merged_path is None and split.enabled(self.out):
            def arrays():
                with mobile.open('rb') as f:
                    f.seek(len(header(0)))
                    while block:=f.read(250000*12):
                        yield np.frombuffer(block,'<f4').reshape(-1,3)
            split.merge_stream(self.out,self.reference.offset,n,arrays())
            target=split.output(self.out,'merged.ply')
            streaming=hasattr(target,'index_digest')
            if streaming:
                sha['merged.ply']=target.digest
                sha['merged.ply.index']=target.index_digest
            else:
                sha['merged.ply']=digest(target)
        elif merge:
            target=Path(merged_path) if merged_path else self.out/'merged.ply'
            if target.exists():
                raise FileExistsError(target)
            tmp=target.with_suffix('.ply.part')
            if shutil.disk_usage(target.parent).free<12*n+1024**3:
                raise OSError('No room for merged output. Use close(merge=False) with streaming service.')
            merged=hashlib.sha256()
            with tmp.open('xb') as out:
                out.write(header(n))
                merged.update(header(n))
                for path,offset in ((fixed,self.reference.offset),(mobile,len(header(0)))):
                    h=hashlib.sha256()
                    with path.open('rb') as src:
                        h.update(src.read(offset))
                        while block:=src.read(4*1024**2):
                            h.update(block)
                            out.write(block)
                            merged.update(block)
                    if h.hexdigest()!=sha[path.name]:
                        raise ValueError('Input changed during merge')
                if out.tell()!=len(header(n))+12*n:
                    raise ValueError('Unexpected merged size')
            tmp.rename(target)
            sha['merged.ply']=merged.hexdigest()
        report=dict(fixed_points=self.reference.n,mobile_points=self.total,merged_points=n,
                    sha256=sha,sensor=CFG,config_sha256=digest(CONFIG),optics_sha256=digest(CAL),
                    frames=self.frames,accepted_frames=sum(r['accepted'] for r in self.frames),
                    seed=self.seed,materialized=bool(merge and not streaming),streamed=streaming,
                    status='MR130 measured' if self.total else 'no accepted MR130 observations',
                    format='mr130/ axial f32 m zero invalid, u32 linear pixel IDs, prior and measured pose')
        if self.indexed:
            report.update(mobile_storage=MODE,format='D: native axial f32, F: accepted u32 pixel IDs. '
                          'Estimated poses and original XYZ digests in each frame. Logical mobile PLY.')
        commit(self.out/'fusion.json',report)
        self.closed=report
        return self.closed


Scanner=MR130
