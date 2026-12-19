"""R09 MR130 capture with sequential estimation and lossless native evidence."""
import hashlib
import json
from pathlib import Path
import shutil
import time
import numpy as np
from .r08_optical import CFG,CONFIG,CAL,local
from .r08_registration import Reference,stable_pixels,inside,apply
from .r08_sensor import check_prior,recover,commit,digest
from .r09_store import write_array as save_array,Mobile,MODE
from .r09_registration import TrajectoryRegistrar,align


def register_depth(image,reference,eyes,margin,T,base_pose,registrar,
                   encoder_sigmas=(.0001,.0002),*,covariance=None):
    """Reconstruct only retained native pixels using a measured pose estimate."""
    candidates=stable_pixels(image)
    p=candidates[::max(1,len(candidates)//45000)]
    source=local(p,image.ravel()[p])
    source=source[inside(apply(source,T),eyes,margin)]
    if registrar is not None:
        T,gate=registrar.register(source,reference,T,base_pose,encoder_sigmas)
    else:
        T,gate=align(source,reference,T,covariance)
    ids=np.empty(0,dtype='<u4')
    points=np.empty((0,3),dtype='<f4')
    if gate['accepted']:
        selected=[]
        for j in range(0,len(candidates),150000):
            tile=candidates[j:j+150000]
            selected.append(tile[inside(recover(tile,image,T),eyes,margin)])
        ids=np.concatenate(selected) if selected else ids
        if not len(ids):
            gate.update(accepted=False,reason='no foreground after structure masks')
        else:
            points=np.empty((len(ids),3),'<f4')
            for j in range(0,len(ids),150000):
                tile=slice(j,j+150000)
                points[tile]=recover(ids[tile],image,T)
    return T,gate,ids,points,len(candidates)


class MR130:
    """Single-volume native indexed output, separate fixed-only reference path."""
    def __init__(self,model,data,out_dir,site='mr130_optical',*,fixed_dir,reference,
                 backend='mujoco_warp',seed=1808):
        self.out=Path(out_dir)
        self.fixed=Path(fixed_dir)
        self.files=self.out/'mr130'
        if self.files.exists() or (self.out/'fusion.json').exists():
            raise FileExistsError('Use a fresh R09 output')
        if type(reference) is not Reference:
            raise ValueError('Expected validated fixed-only Reference')
        reference.validate(self.fixed)
        run=json.loads((self.fixed/'run.json').read_bytes())
        if reference.n!=run['points']:
            raise ValueError('Fixed reference count')
        self.reference=reference
        self.eyes=np.asarray([p['xyz'] for p in run['stations']],float).reshape(-1,3)
        self.margin=run['acquisition']['fixture_margin_m']
        self.seed=seed
        if backend!='mujoco_warp':
            raise ValueError('R09 mission requires official MuJoCo Warp')
        from .r08_wrist_mjwarp import Exposure as GPUExposure
        self.camera=GPUExposure(model,data,site,seed,backend,device='cuda:0')
        self.frames=[]
        self.total=0
        self.closed=None
        self.last=-np.inf
        self.last_world_xyz=np.empty((0,3),'<f4')
        self.files.mkdir()

    def capture_sequence(self,t,T,base_pose,registrar,*,settled_s=1.,encoder_sigmas=(.0001,.0002)):
        return self.capture_covariance(t,T,settled_s,registrar=registrar,
                                       base_pose=base_pose,encoder_sigmas=encoder_sigmas)

    def capture_covariance(self,t,T,settled_s=1.,covariance=None,*,registrar=None,
                           base_pose=None,encoder_sigmas=(.0001,.0002)):
        if self.closed is not None:
            raise RuntimeError('Closed R09 capture')
        prior=np.asarray(T,float)
        if registrar is not None:
            if type(registrar) is not TrajectoryRegistrar or base_pose is None:
                raise ValueError('Expected sequential measured odometry')
            covariance=registrar.raw.camera_covariance(base_pose,prior,encoder_sigmas)
        C=np.asarray(covariance,float)
        if C.shape!=(6,6) or not np.isfinite(C).all():
            raise ValueError('Expected measured covariance')
        sigma_t=float(np.sqrt(np.linalg.eigvalsh(C[:3,:3])[-1]))
        sigma_r=float(np.sqrt(np.linalg.eigvalsh(C[3:,3:])[-1]))
        check_prior(prior,sigma_t,sigma_r)
        if not np.isfinite([t,settled_s]).all() or t<0 or t-self.last<CFG['capture_allowance_s']-1e-6:
            raise ValueError('Invalid or overlapping exposure')
        self.last_world_xyz=np.empty((0,3),'<f4')
        if settled_s<CFG['settle_allowance_s']-1e-6:
            return dict(t=t,accepted=False,points=0,reason='hold until stationary')
        # Two f32/u32 native arrays, metadata and 8 GiB free-space floor.
        if shutil.disk_usage(self.out).free<(8<<30)+2*2448*2048*4+1_000_000:
            raise OSError('R09 free-space reserve before exposure')
        tic=time.monotonic()
        image,ledger=self.camera.full()
        self.last=t
        stem=self.files/f'{len(self.frames):05d}'
        depth=stem.with_suffix('.z.npy')
        ids_file=stem.with_suffix('.pixels.npy')
        depth_hash=save_array(depth,image)
        T,gate,ids,rows,stable=register_depth(image,self.reference,self.eyes,self.margin,prior,
                                                     base_pose,registrar,encoder_sigmas,covariance=C)
        ids_hash=save_array(ids_file,ids)
        self.last_world_xyz=rows
        entry=dict(t=float(t),settled_s=float(settled_s),points=len(ids),offset=self.total,
                   estimated_world_T_camera=T.tolist(),prior=prior.tolist(),
                   uncertainty_m=sigma_t,uncertainty_rad=sigma_r,
                   stable_pixels=stable,depth=depth.name,depth_sha256=depth_hash,
                   pixels=ids_file.name,pixels_sha256=ids_hash,pixel_volume='primary',
                   xyz_sha256=hashlib.sha256(rows).hexdigest(),
                   wall_s=time.monotonic()-tic,**ledger,**gate)
        commit(stem.with_suffix('.json'),entry)
        self.frames.append(entry)
        self.total+=len(ids)
        return entry

    def close(self,*,merge=False):
        if merge:
            raise ValueError('Use the R09 compact export builder')
        if self.closed is not None:
            return self.closed
        report=dict(fixed_points=self.reference.n,mobile_points=self.total,
                    merged_points=self.reference.n+self.total,
                    sha256={'scan.ply':self.reference.sha,
                            'mobile.ply':Mobile(self.out,self.frames,self.total).digest()},
                    sensor=CFG,config_sha256=digest(CONFIG),optics_sha256=digest(CAL),
                    frames=self.frames,accepted_frames=sum(r['accepted'] for r in self.frames),
                    seed=self.seed,materialized=False,streamed=True,mobile_storage=MODE,
                    status='R09 measured sequential registration',fixed_reference=str(self.fixed.resolve()),
                    format='Native axial f32 and accepted u32 IDs, logical XYZ PLY')
        commit(self.out/'fusion.json',report)
        self.closed=report
        return report
