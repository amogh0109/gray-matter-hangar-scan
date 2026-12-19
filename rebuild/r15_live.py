"""R15 live measured registration adapter, isolated from prior acquisitions."""
import hashlib
import shutil
import time

import numpy as np

from .r08_optical import CFG
from .r08_sensor import check_prior, commit
from .r09_sensor import MR130 as NativeSensor, save_array, Mobile, MODE, CONFIG, CAL, digest
from .r15_keyframe_registration import register_depth
from .r12_mobile_recovery import RecoveryStripController as Controller
from .r12_navigation_state import NavigationState


class MR130(NativeSensor):
    """Identical native GPU exposure and retained format, R15 measured keyframe recovery estimator."""
    def capture_covariance(self,t,T,settled_s=1.,covariance=None,*,registrar=None,
                           base_pose=None,encoder_sigmas=(.0001,.0002)):
        if self.closed is not None or type(registrar) is not NavigationState or base_pose is None:
            raise ValueError('Expected open R15 sensor with sequential measured registrar')
        prior = np.asarray(T,float)
        base = np.asarray(base_pose,float)
        options=registrar.registration_inputs(prior,base)
        C=options['raw_covariance']
        sigma_t = float(np.sqrt(np.linalg.eigvalsh(C[:3,:3])[-1]))
        sigma_r = float(np.sqrt(np.linalg.eigvalsh(C[3:,3:])[-1]))
        check_prior(prior,sigma_t,sigma_r)
        if not np.isfinite([t,settled_s]).all() or t<0 or t-self.last<CFG['capture_allowance_s']-1e-6:
            raise ValueError('Invalid or overlapping exposure')
        self.last_world_xyz=np.empty((0,3),'<f4')
        if settled_s<CFG['settle_allowance_s']-1e-6:
            return dict(t=t,accepted=False,points=0,reason='hold until stationary',registration_mode=options['mode'])
        if shutil.disk_usage(self.out).free<(8<<30)+2*2448*2048*4+1_000_000:
            raise OSError('R15 free-space reserve before exposure')
        tic=time.monotonic()
        image,ledger=self.camera.full()
        self.last=t
        stem=self.files/f'{len(self.frames):05d}'
        depth=stem.with_suffix('.z.npy')
        ids_file=stem.with_suffix('.pixels.npy')
        depth_hash=save_array(depth,image)
        final,gate,ids,rows,stable=register_depth(image,self.reference,self.eyes,self.margin,**options)
        ids_hash=save_array(ids_file,ids)
        entry=dict(t=float(t),settled_s=float(settled_s),points=len(ids),offset=self.total,
                   estimated_world_T_camera=final.tolist(),prior=prior.tolist(),
                   uncertainty_m=sigma_t,uncertainty_rad=sigma_r,stable_pixels=stable,
                   depth=depth.name,depth_sha256=depth_hash,pixels=ids_file.name,pixels_sha256=ids_hash,
                   pixel_volume='primary',xyz_sha256=hashlib.sha256(rows).hexdigest(),
                   wall_s=time.monotonic()-tic,anchor_count=registrar.anchor_count,
                   preselected_mode=options['mode'],**ledger,**gate)
        commit(stem.with_suffix('.json'),entry)
        self.frames.append(entry)
        self.total+=len(ids)
        self.last_world_xyz=rows
        return entry

    def close(self,*,merge=False):
        if merge:
            raise ValueError('Use the compact measured export builder')
        if self.closed is not None:
            return self.closed
        report=dict(fixed_points=self.reference.n,mobile_points=self.total,
                    merged_points=self.reference.n+self.total,
                    sha256={'scan.ply':self.reference.sha,
                            'mobile.ply':Mobile(self.out,self.frames,self.total).digest()},
                    sensor=CFG,config_sha256=digest(CONFIG),optics_sha256=digest(CAL),
                    frames=self.frames,accepted_frames=sum(r['accepted'] for r in self.frames),
                    seed=self.seed,materialized=False,streamed=True,mobile_storage=MODE,
                    status='R15 measured sequential tracking and gated keyframe recovery',
                    fixed_reference=str(self.fixed.resolve()),
                    format='Native axial f32 and accepted u32 IDs, logical XYZ PLY')
        commit(self.out/'fusion.json',report)
        self.closed=report
        return report

