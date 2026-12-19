"""Isolated D435f uncertainty candidate for a future engineering run.

No activation by import or environment. The existing runner and archive do
not call this module. Only the physics boundary accesses simulator positions.
"""
import numpy as np
from scipy.ndimage import gaussian_filter
from scipy.spatial.transform import Rotation

from .mobile_rig import BASE,CAMERA,RADIUS
from .mobile_scan_sensor import (Exposure,profile,from_report,vectors,W,H,FX,FY,
                                 NEAR,FAR,BASELINE)

VERSION='d435f-variance-v3'
SAFETY='rbkairos-safety-d435f'
WHITE='d435f-white-bench-v3'
SHEET='https://www.realsenseai.com/wp-content/uploads/2026/03/RealSense-D400-Series-Datasheet-Mar-2026.pdf'
PROJECTOR='https://dev.realsenseai.com/docs/projectors/'
STEREO='https://www.realsenseai.com/wp-content/uploads/2019/11/BKMs_Tuning_RealSense_D4xx_Cam.pdf'
DISPARITY=.14
UNIT=.003
FRAME=.003
# Preserve the previous conservative 2% total engineering scale at 2 m.
# Conditional spatial/temporal allocation is a hypothesis, not a factory fit.
STATIC=float(np.sqrt(.02**2-UNIT**2-FRAME**2-(2*DISPARITY/(FX*BASELINE))**2))


def settings(*,white_bench=False):
    cfg=profile('D435f')
    kpi=dict(cfg['quality_spec'],minimum_fill_pct=99,laser_mw=150,
             target='textureless white, auto exposure, typical factory conditions')
    return dict(cfg,noise_model=WHITE if white_bench else VERSION,
        noise='Engineering covariance proxy. Preserve 2% total depth scale at 2 m. '
              'Reported sigma_ratio only applies at 2 m. No installed calibration.',
        datasheet_url=SHEET,source_sections='D400 March 2026 pp 65-66, 73, 83-86, 89-91',
        quality_spec=kpi,dropout=.01 if white_bench else cfg['dropout'],
        sigma_floor_m=None,sigma_ratio=.02,
        uncertainty=dict(disparity_sigma_px=DISPARITY,static_pixel_sigma_ratio=STATIC,
           static_correlation_filter_sigma_px=1.,unit_scale_sigma=UNIT,frame_scale_sigma=FRAME,
           disparity_step_px=1/32,depth_step_m=.001,baseline_m=BASELINE,
           nominal_intrinsics_px=[float(FX),float(FY),W/2-.5,H/2-.5],
           model='Z = fB / round32(fB/z + disparity error), then multiplicative unit, pixel and frame terms',
           assumptions='D435 single active camera example used as a proxy for fluctuating disparity. '
                       'Fixed pixel scale is a conservative residual budget. '
                       'Ray support and working range gate precede random losses.',
           qualification='Bench target only. No reflectance, incidence albedo law, serial calibration, '
                         'photometric exposure, projected dot matching or automatic gain simulation.',
           sources=[SHEET+'#page=85',PROJECTOR,STEREO+'#page=3']))


def resolve(report,*,replay=False):
    """Return (config, exposure class). Never infer experimental mode from scene."""
    if 'depth_noise_profile' not in report:
        return from_report(report,replay=replay),Exposure
    if report.get('mobile_profile')!=SAFETY or report['depth_noise_profile']!=VERSION:
        raise ValueError('Unrecognized D435f noise selection or incompatible hardware')
    return settings(),VarianceExposure


class VarianceExposure(Exposure):
    """Native Z16 at the existing stereo baseline and assumed optical datum."""
    def __init__(self,model,data,seed=1138,*,sensor=None):
        cfg=settings() if sensor is None else sensor
        if cfg!=settings(white_bench=cfg.get('noise_model')==WHITE):
            raise ValueError('Unrecognized D435f parameter set')
        super().__init__(model,data,seed,sensor=cfg)
        rng=np.random.default_rng([seed,435,3])
        pattern=gaussian_filter(rng.standard_normal((H,W)),1.,mode='reflect')
        self.pixel_scale=STATIC*((pattern-pattern.mean())/pattern.std()).ravel()

    def read(self,pixel):
        # Same native field, baseline, stereo and NIR visibility as release03.
        body=self.data.body(BASE)
        rot=body.xmat.reshape(3,3)
        origin=body.xpos+rot@(np.array(CAMERA)-[0,0,RADIUS]+self.mount_error)
        optical=rot@Rotation.from_rotvec([0,self.pitch_error,self.yaw_error]).as_matrix()
        ids=pixel.ravel()
        v=vectors(ids)
        z=self._distances(origin,v@optical.T)/np.linalg.norm(v,axis=1)
        keep=np.flatnonzero((z>=NEAR)&(z<=FAR))

        def visible(i,offset,slopes):
            to_point=v[i]*z[i,None]+[0.,offset,0.]
            inside=(np.abs(to_point[:,1:])<=z[i,None]*slopes).all(axis=1)
            beam=to_point[inside]
            d=self._distances(origin-offset*optical[:,1],beam@optical.T)
            return i[inside][np.abs(d-np.linalg.norm(beam,axis=1))<.002]

        stereo=visible(keep,BASELINE,np.array([W/(2*FX),H/(2*FY)]))
        optical_cfg=self.sensor['optical']
        good=visible(stereo,optical_cfg['projector_right_of_left_m'],
                     np.tan(np.deg2rad(optical_cfg['projector_fov_deg'])/2))
        self.projector_excluded=int(len(stereo)-len(good))
        common=self.scale_error+self.rng.normal(0.,FRAME)
        d=FX*BASELINE/z[good]+self.rng.normal(0.,DISPARITY,len(good))
        d=np.rint(d*32)/32
        measured=np.divide(FX*BASELINE,d,out=np.full_like(d,np.inf),where=d>0.)
        measured*=1.+common+self.pixel_scale[ids[good]]
        valid=((measured>=NEAR)&(measured<=FAR)&
               (self.rng.random(len(good))>=self.sensor['dropout']))
        out=np.zeros(pixel.size,np.uint16)
        out[good[valid]]=np.rint(measured[valid]*1000).astype(np.uint16)
        return out.reshape(pixel.shape)
