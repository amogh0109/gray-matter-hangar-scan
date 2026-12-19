"""Small static optical bench check. Never run on a user's unknown object."""
import json
import os
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np
from .mobile_rig import CAMERA, BASE, RADIUS
from .mobile_scan_sensor import Exposure,profile,W,H,FX,NEAR,FAR,BASELINE,vectors


def correlated_profile(*,white_target=False):
    """Explicit D435f sensitivity profile, separate from the frozen release.

    Preserve the total depth variance. A fixed pixel field persists for the
    life of the camera. Typical factory metrics do not calibrate this unit.
    """
    settings=profile('D435f')
    return dict(settings,noise_model='d435f-pixel-v2',temporal_ratio=.01,
                dropout=.01 if white_target else settings['dropout'],
                target='factory white target proxy' if white_target else 'matte engineering assumption',
                quality_url='https://www.realsenseai.com/wp-content/uploads/2026/03/'
                            'RealSense-D400-Series-Datasheet-Mar-2026.pdf#page=85',
                noise='2% assumed total sigma split across static pixel, unit, frame and temporal terms. '
                      '1% temporal target includes frame common mode. Spatial covariance uncalibrated.')


class _BenchExposure(Exposure):
    """Offline sensitivity test only. Same optical paths as the frozen D435f
    exposure, separate depth perturbation for the static test target.
    """
    def __init__(self,model,data,*,sensor,seed=1138):
        super().__init__(model,data,seed,sensor=sensor)
        self.pattern=np.random.default_rng([seed,435,2]).standard_normal(W*H)

    def read(self, pixel):
        """Left imager depth in mm. Zero marks an invalid stereo measurement."""
        body = self.data.body(BASE)
        rotation = body.xmat.reshape(3,3)
        origin = body.xpos + rotation@(np.array(CAMERA)-[0,0,RADIUS]+self.mount_error)
        from scipy.spatial.transform import Rotation
        optical = rotation @ Rotation.from_rotvec([0,self.pitch_error,self.yaw_error]).as_matrix()
        v = vectors(pixel.ravel())
        distance = self._distances(origin, v@optical.T)
        depth = distance/np.linalg.norm(v, axis=1)
        i = np.flatnonzero((depth>=NEAR)&(depth<=FAR))
        # Reject exposure outside the right imager or occluded in that image.
        right = v[i]*depth[i,None]+[0,BASELINE,0]
        in_fov = right[:,1] < depth[i]*W/(2*FX)
        i,right = i[in_fov],right[in_fov]
        right_distance = self._distances(origin-BASELINE*optical[:,1],right@optical.T)
        i = i[np.abs(right_distance-np.linalg.norm(right,axis=1))<.002]
        self.projector_excluded=0
        if self.sensor['variant']=='D435f':
            # Low ambient NIR case. The IR-pass pair cannot rely on visible
            # texture. Require an unobstructed active path as well as stereo.
            info=self.sensor['optical']
            offset=info['projector_right_of_left_m']
            to_hit=v[i]*depth[i,None]+[0.,offset,0.]
            slope=np.tan(np.deg2rad(info['projector_fov_deg'])/2.)
            inside=(np.abs(to_hit[:,1:])<=depth[i,None]*slope).all(axis=1)
            beam=to_hit[inside]
            d=self._distances(origin-offset*optical[:,1],beam@optical.T)
            lit=i[inside][np.abs(d-np.linalg.norm(beam,axis=1))<.002]
            self.projector_excluded=int(len(i)-len(lit))
            i=lit
        z = depth[i]
        # Gaussian test model, static scale bias and correlated exposure error.
        # The vendor accuracy bound is not a measured standard deviation.
        sigma = np.maximum(self.sensor['sigma_floor_m'],self.sensor['sigma_ratio']*z)
        common = self.scale_error+self.rng.normal(0,.003)
        varying=self.sensor['temporal_ratio']*z
        unit=.003*z
        static_var=sigma**2-unit**2-varying**2
        white_var=varying**2-unit**2
        if np.any(static_var<0) or np.any(white_var<0):
            raise ValueError('Inconsistent total and temporal noise model')
        fixed=self.pattern[pixel.ravel()[i]]*np.sqrt(static_var)
        z=z*(1+common)+fixed+self.rng.normal(0,np.sqrt(white_var))
        valid = (z>=NEAR)&(z<=FAR)&(self.rng.random(len(z))>=self.sensor['dropout'])
        image = np.zeros(pixel.size,np.uint16)
        image[i[valid]] = np.rint(z[valid]*1000).astype(np.uint16)
        return image.reshape(pixel.shape)


def bench(settings,n=10):
    # Full native frame of a single planar calibration target. No object STL.
    x,y,z=CAMERA
    m=mj.MjModel.from_xml_string(f"""<mujoco><worldbody>
        <body name="{BASE}" pos="0 0 {RADIUS}"/>
        <geom type="box" size=".01 2 2" pos="{x+1.51} {y} {z}"/>
        </worldbody></mujoco>""")
    d=mj.MjData(m)
    mj.mj_forward(m,d)
    cls=_BenchExposure if settings.get("noise_model") else Exposure
    camera=cls(m,d,sensor=settings)
    total=np.zeros((576,1024),float)
    sq=total.copy()
    valid=total.copy()
    spatial=[]
    residual=[]
    v,u=np.indices(total.shape)
    matrix=np.column_stack((np.ones(total.size),v.ravel(),u.ravel()))
    with patch.dict(os.environ,GMR_D435_CPU='1'):
        for _ in range(n):
            frame=camera.full()
            assert frame.shape==(720,1280)
            depth=frame[72:-72,128:-128].astype(float)
            ok=depth>0
            total+=depth
            sq+=depth**2
            valid+=ok
            design=matrix[ok.ravel()]
            out=depth[ok]
            fit=np.linalg.lstsq(design,out,rcond=None)[0]
            spatial.append(np.std(out-design@fit)/15.)
            residual.append((np.mean(out)-1500.)/15.)
    enough=valid>=2
    var=np.maximum(0.,(sq[enough]-total[enough]**2/valid[enough])/(valid[enough]-1))
    return dict(images=n,fill_pct=float(valid.mean()/n*100),
                spatial_plane_std_pct=float(np.mean(spatial)),
                mean_bias_pct=float(np.mean(residual)),
                temporal_pixel_rms_pct=float(np.sqrt(var.mean())/15.),
                mean_temporal_pixel_std_pct=float(np.sqrt(var).mean()/15.))


class Noise(unittest.TestCase):
    def test_no_runtime_selection(self):
        from .runner import mobile_settings,SAFETY,REFERENCE
        with patch.dict(os.environ,GRAYMATTER_D435F_NOISE='d435f-pixel-v2'):
            self.assertEqual(mobile_settings(SAFETY),profile('D435f'))
            self.assertEqual(mobile_settings(REFERENCE),profile('D435'))
            self.assertNotEqual(mobile_settings(SAFETY),correlated_profile())

    def test_repeatability(self):
        results={}
        for k,cfg in [('archive',profile('D435f')),('field',correlated_profile()),
                      ('white',correlated_profile(white_target=True))]:
            results[k]=bench(cfg)
        print(json.dumps(results,indent=2))
        # Check estimated parameters with sampling tolerance, no factory certification.
        self.assertTrue(1.8<results['archive']['temporal_pixel_rms_pct']<2.1)
        for k in ('field','white'):
            self.assertTrue(.89<results[k]['temporal_pixel_rms_pct']<1.11)
            self.assertTrue(1.85<results[k]['spatial_plane_std_pct']<2.05)
            self.assertLess(abs(results[k]['mean_bias_pct']),2.)
        self.assertAlmostEqual(results['field']['fill_pct'],results['archive']['fill_pct'],places=4)
        self.assertAlmostEqual(results['white']['fill_pct'],99,delta=.05)
        self.assertNotIn('noise_model',profile('D435f'))
