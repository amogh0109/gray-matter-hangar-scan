"""Physics-side RealSense D435 and opt-in D435f. Only depths cross this boundary."""
import os
import mujoco as mj
import numpy as np

from .mobile_rig import BASE, CAMERA, CONFIG, RADIUS

DATASHEET=('https://www.realsenseai.com/wp-content/uploads/2025/09/'
           'Intel-RealSense-D400-Series-Datasheet-October-2025.pdf')


def profile(name):
    """Select a documented optical SKU without changing archived D435 parameters."""
    if name not in ('D435','D435f'):
        raise ValueError('GRAYMATTER_DEPTH_CAMERA must be D435 or D435f')
    original=dict(CONFIG['sensors'][0])
    if (original['resolution']!=[1280,720] or original['fov_deg']!=[87,58] or
            original['range_m']!=[.3,3.] or original['sample_stride']!=1):
        raise ValueError('Unsupported shared depth geometry')
    original.update(variant=name)
    if name=='D435':
        return original
    return dict(original,model='RealSense D435f',datasheet_url=DATASHEET,
        kit='Robotnik RB-KAIROS Safety',standalone_reference_usd=399,additional_cost_usd=0,
        cost_note='Included camera. Standalone retail reference only.',
        order='https://store.realsenseai.com/buy-realsense-depth-camera-d435f.html',
        bundle_url='https://static.generation-robots.com/media/robotnik-datasheet-rb-kairos-en.pdf#page=2',
        industrial_url='https://www.realsenseai.com/products/430-series/',
        source_sections='D400 337029-017 pp 22, 67-69, 75, 85-87, 89-92 and IR projector specifications',
        filter=dict(name='CLAREX NIR-75N',nominal_cuton_nm=750,nominal_thickness_mm=.5,
                    path='Both stereo imagers. RGB and projector openings clear.'),
        optical=dict(depth_start_behind_front_glass_mm=4.7,thread_to_left_imager_mm=17.5,
                     stereo_baseline_m=.050,projector_right_of_left_m=.029,
                     projector_fov_deg=[90,63],wavelength_nm=850,wavelength_tolerance_nm_at_20C=10,
                     assumed_mount_floor_m=list(CAMERA),
                     extrinsic='D435 Xacro optical origin assumed unchanged. Verify mounted reference.'),
        mode=dict(transport='USB 3.1 Gen 1',z16_rates_hz=[6,15,30],min_z_m=.28,
                  usage='One native frame per settled stop. 0.3 to 3 m working interval.'),
        quality_spec=dict(condition='HD up to 2 m, 80% ROI',z_accuracy_pct=2,
                          spatial_noise_pct_max=2,temporal_noise_pct_max=1),
        noise='Same assumed depth sigma, correlated bias and dropout as D435. No claimed precision gain.',
        response='nir-direct-v1. Low ambient NIR assumed. Stereo and direct projector visibility required. '
                 'Assume coplanar parallel optics. No radiometry, dot matching or material calibration.')


PROFILES={'rbkairos-safety-d435f':'D435f','rbkairos-reference-d435':'D435'}


def from_report(report,*,replay=False):
    key=report.get('mobile_profile')
    if 'depth_noise_profile' in report:
        from .mobile_scan_envelope import VERSION,settings
        if key!='rbkairos-safety-d435f' or report['depth_noise_profile']!=VERSION:
            raise ValueError('Incompatible or unknown depth_noise_profile')
        return settings()
    if key is not None:
        if key not in PROFILES:
            raise ValueError('Unknown mobile_profile')
        return profile(PROFILES[key])
    return profile('D435' if replay else os.environ.get('GRAYMATTER_DEPTH_CAMERA','D435'))


SENSOR=profile('D435')
W,H = SENSOR['resolution']
FX,FY = np.array([W,H]) / (2*np.tan(np.deg2rad(SENSOR['fov_deg'])/2))
NEAR,FAR = SENSOR['range_m']
BASELINE = .050
MASK = np.array([1,0,0,0,0,0], np.uint8)


def vectors(pixel):
    """Rectified pixel centers. Forward +X, left +Y, up +Z."""
    v,u = np.divmod(pixel, W)
    return np.column_stack((np.ones(len(u)), (W/2-u-.5)/FX, (H/2-v-.5)/FY))


def pixels(stride):
    return (np.arange(stride//2,H,stride)[:,None]*W +
            np.arange(stride//2,W,stride)[None,:]).astype(np.int32)


class Exposure:
    def __init__(self, model, data, seed=1138, *,sensor=None):
        self.model, self.data = model, data
        self.sensor = SENSOR if sensor is None else sensor
        self.projector_excluded=0
        self.rng = np.random.default_rng(seed)
        self.scale_error = self.rng.normal(0,.003)
        self.mount_error = self.rng.normal(0,.001,3)
        self.pitch_error, self.yaw_error = self.rng.normal(0,.0015,2)
        self.backend = 'MuJoCo mj_multiRay'
        self.accel = None
        self.indoor=None
        if self.sensor.get('noise_model')=='d435f-envelope-v1':
            from .mobile_scan_envelope import Indoor
            self.indoor=Indoor(seed,self.sensor)

    def _distances(self, origin, v):
        n = len(v)
        if not n:
            return np.empty(0)
        rays = np.ascontiguousarray(v/np.linalg.norm(v,axis=1)[:,None])
        if self.accel is not None:
            return self.accel.trace(origin,rays,FAR*1.6)
        ids, d = np.empty(n,np.int32), np.empty(n)
        mj.mj_multiRay(self.model, self.data, origin, rays.ravel(), MASK, True, -1,
                       ids, d, None, n, FAR*1.6)
        return d

    def full(self):
        """Every imager location, with stereo validity, no decimation."""
        if self.accel is None and os.environ.get('GMR_D435_CPU')!='1':
            try:
                from .mobile_scan_warp import StaticRays
                self.accel = StaticRays(self.model,self.data)
                self.backend = 'NVIDIA Warp, compiled MuJoCo optical meshes'
            except (ImportError,RuntimeError) as error:
                self.backend = f'MuJoCo mj_multiRay ({error})'
        return self.read(pixels(1))

    def read(self, pixel):
        """Left imager depth in mm. Zero marks an invalid stereo measurement."""
        if self.indoor is not None:
            return self.indoor.read(self,pixel)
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
        z = z*(1+common)+self.rng.normal(0,np.sqrt(np.maximum(0,sigma**2-2*(.003*z)**2)))
        valid = (z>=NEAR)&(z<=FAR)&(self.rng.random(len(z))>=self.sensor['dropout'])
        image = np.zeros(pixel.size,np.uint16)
        image[i[valid]] = np.rint(z[valid]*1000).astype(np.uint16)
        return image.reshape(pixel.shape)
