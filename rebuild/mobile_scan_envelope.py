"""Opt-in D435f indoor engineering envelope. Physics side only.

Nominal white-plane factory limits bound one hypothesis for plain matte
surfaces. Actual IR power, texture, reflectance and calibration are unknown.
"""
import numpy as np
from scipy.ndimage import gaussian_filter
from scipy.special import ndtri
from scipy.spatial.transform import Rotation

from .mobile_rig import BASE,CAMERA,RADIUS
from .mobile_scan_sensor import FX,FY,W,H,BASELINE,profile,vectors

VERSION='d435f-envelope-v1'
SHEET='https://www.realsenseai.com/wp-content/uploads/2026/03/RealSense-D400-Series-Datasheet-Mar-2026.pdf'
ZMIN,ZMAX=.28,3.
# Max p rounded down to 1 ppm, binom.sf(5898,589824,p) <= 1e-6.
LOSS=.009397
DISPARITY=.14
GAIN=.003
STATIC=float(np.sqrt(.02**2-2*GAIN**2-(2*DISPARITY/(FX*BASELINE))**2))


def settings():
    base=profile('D435f')
    return dict(base,noise_model=VERSION,datasheet_url=SHEET,
        source_sections='March 2026 pp 65-66, 68, 73, 84-86, 89-91',
        range_m=[ZMIN,ZMAX],sigma_floor_m=None,sigma_ratio=.02,dropout=LOSS,
        mode=dict(base['mode'],usage='One native settled frame. Geometric 0.28-3 m. Raw Z16 tails preserved. '
                  'Fusion restricts measured depth to the same interval.',nominal_fps=30),
        noise='Engineering envelope. sigma_ratio is first-order overall scale only at 2 m. '
              'dropout is the conditional model through 2 m, not a measured device probability.',
        response='Direct 850 nm projector and stereo visibility. Plain diffuse matte, low ambient NIR, '
                 'adequate return assumed. No radiometry, dot matching, thermal drift or exposure simulation.',
        quality_spec=dict(base['quality_spec'],minimum_fill_pct=99,
              target='Flat white textureless target, 150 mW, auto exposure. Controlled proxy only.'),
        uncertainty=dict(disparity_sigma_px=DISPARITY,disparity_step_px=1/32,depth_step_m=.001,
            unit_scale_sigma=GAIN,frame_scale_sigma=GAIN,static_pixel_sigma_ratio=STATIC,
            static_filter_sigma_px=1.,loss_latent_persistent_fraction=.5,
            visibility_tolerance_m=.002,eligible_loss_through_2m=LOSS,
            loss_derivation='Largest ppm below binomial survival limit for 5898 losses, '
                            '589824 eligible IID sites in one frame, tail <=1e-6.',
            beyond_2m='Extrapolation: conditional loss times (z/2)^2, increasing disparity effect.',
            field_limits='Unknown for dark, low NIR reflectance, grazing, interference or heated devices.',
            source_notes='D435 example motivates 0.14 px scale, not measured D435f temporal scatter. '
                         'Unit, frame and pixel contributions and correlation are modeling assumptions.',
            sources=[SHEET+'#page=85','https://dev.realsenseai.com/docs/projectors/',
                     'https://www.realsenseai.com/wp-content/uploads/2019/11/BKMs_Tuning_RealSense_D4xx_Cam.pdf#page=3']))


class Indoor:
    """One per sensor instance. Same nominal pinhole and mount as the original camera."""
    def __init__(self,seed,sensor):
        if sensor!=settings():
            raise ValueError('Invalid D435f envelope configuration')
        # Preserve the prior v3 optical field and use an independent loss stream.
        rng=np.random.default_rng([seed,435,3])
        a=gaussian_filter(rng.standard_normal((H,W)),1.,mode='reflect')
        self.static=STATIC*((a-a.mean())/a.std()).ravel()
        self.loss_rng=np.random.default_rng([seed,435,4])
        self.persist=self.loss_rng.standard_normal(H*W)

    def read(self,cam,pixel):
        if pixel.shape!=(H,W) or not np.array_equal(pixel.ravel(),np.arange(W*H,dtype=np.int32)):
            raise ValueError('D435f envelope requires a complete native exposure')
        body=cam.data.body(BASE)
        rot=body.xmat.reshape(3,3)
        origin=body.xpos+rot@(np.array(CAMERA)-[0,0,RADIUS]+cam.mount_error)
        optical=rot@Rotation.from_rotvec([0.,cam.pitch_error,cam.yaw_error]).as_matrix()
        v=vectors(pixel.ravel())
        z=cam._distances(origin,v@optical.T)/np.linalg.norm(v,axis=1)
        eligible=np.flatnonzero((z>=ZMIN)&(z<=ZMAX))

        def visible(idx,offset,slope):
            vec=v[idx]*z[idx,None]+[0.,offset,0.]
            inside=(np.abs(vec[:,1:])<=z[idx,None]*slope).all(axis=1)
            beam=vec[inside]
            distance=cam._distances(origin-offset*optical[:,1],beam@optical.T)
            return idx[inside][np.abs(distance-np.linalg.norm(beam,axis=1))<.002]

        stereo=visible(eligible,BASELINE,np.array([W/(2*FX),H/(2*FY)]))
        spec=cam.sensor['optical']
        lit=visible(stereo,spec['projector_right_of_left_m'],
                    np.tan(np.deg2rad(spec['projector_fov_deg'])/2.))
        cam.projector_excluded=int(len(stereo)-len(lit))
        scale=1.+cam.scale_error+cam.rng.normal(0.,GAIN)+self.static[lit]
        disp=FX*BASELINE/z[lit]+cam.rng.normal(0.,DISPARITY,len(lit))
        disp=np.rint(disp*32)/32
        mm=np.rint(np.divide(FX*BASELINE*1000.,disp,out=np.zeros_like(disp),where=disp>0.)*scale)
        # No quota. Independent sites within each frame, persistent component across frames.
        latent=(self.persist[lit]+self.loss_rng.standard_normal(len(lit)))/np.sqrt(2)
        lost=latent<ndtri(LOSS*np.maximum(1.,z[lit]/2.)**2)
        valid=(~lost)&(mm>=1)&(mm<=65535)
        out=np.zeros(pixel.size,np.uint16)
        out[lit[valid]]=mm[valid].astype(np.uint16)
        cam.losses=dict(no_hit_or_outside=int(pixel.size-len(eligible)),
                        stereo=int(len(eligible)-len(stereo)),projector=cam.projector_excluded,
                        stochastic=int(lost.sum()),invalid_z16=int((~lost&~valid).sum()))
        return out.reshape(pixel.shape)
