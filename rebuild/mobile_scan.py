"""Bounded mobile acquisition. Physics is isolated in mobile_scan_sensor.Exposure."""
from pathlib import Path
import hashlib
import json
import shutil

import numpy as np
from plyfile import PlyData
from scipy.spatial import cKDTree

from .mobile_rig import CAMERA
from .mobile_scan_sensor import Exposure, pixels, W, H, FX, FY, BASELINE, from_report, PROFILES
from .mobile_scan_registration import deproject, foreground, interior, world, SupportFilter
from .mobile_scan_refine import quality,refine
from . import mobile_scan_bundle as bundle
from . import split_storage

TRAVEL_PERIOD = 1.


def read_ply(path):
    ply = PlyData.read(str(path),mmap='r')
    if ply.byte_order!='<' or ply.text:
        raise ValueError('Expected binary little-endian PLY')
    data = ply['vertex'].data
    if data.dtype.names!=('x','y','z') or any(data.dtype[k]!=np.dtype('<f4') for k in 'xyz'):
        raise ValueError('Expected XYZ float32 fields')
    xyz = data.view('<f4').reshape(-1,3)
    for i in range(0,len(xyz),250000):
        if not np.isfinite(xyz[i:i+250000]).all():
            raise ValueError('Non-finite measured XYZ')
    return xyz


def write_ply(path, *arrays):
    n = sum(len(a) for a in arrays)
    header = ('ply\nformat binary_little_endian 1.0\ncomment metres Z up\n'
              f'element vertex {n}\nproperty float x\nproperty float y\nproperty float z\nend_header\n')
    tmp = path.with_suffix('.ply.tmp')
    with tmp.open('wb') as f:
        f.write(header.encode('ascii'))
        for a in arrays:
            np.asarray(a,dtype='<f4').tofile(f)
    tmp.replace(path)


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream,'sha256').hexdigest()


def fixed_index(path):
    """Index only measured low returns for ICP. Retain all XYZ in the source stream."""
    ply=PlyData.read(str(path),mmap='r')
    data=ply['vertex'].data
    if ply.text or ply.byte_order!='<' or data.dtype.names!=('x','y','z') or data.dtype.itemsize!=12:
        raise ValueError('Need binary little-endian float XYZ')
    n=len(data)
    offset=path.stat().st_size-n*12
    with path.open('rb') as fp:
        if not 0<offset<65536 or not fp.read(offset).rstrip().endswith(b'end_header'):
            raise ValueError('Unexpected fixed PLY layout')
    # Deterministic priority reservoir solely for the registration search tree.
    if n<=2000000:
        # A bounded small index must not pin the source file on Windows.
        return np.array(read_ply(path),copy=True),n,offset
    del ply,data
    rng=np.random.default_rng(37)
    index=np.empty((0,3),dtype='<f4')
    rank=np.empty(0)
    with path.open('rb') as stream:
        stream.seek(offset)
        for i in range(0,n,250000):
            xyz=np.fromfile(stream,dtype='<f4',count=3*min(250000,n-i)).reshape(-1,3)
            if not np.isfinite(xyz).all():
                raise ValueError('Invalid fixed XYZ')
            xyz=xyz[xyz[:,2]<2.4]
            if not len(xyz):
                continue
            score=rng.random(len(xyz))
            keep=score<rank.max() if len(rank)==1000000 else slice(None)
            rank=np.concatenate([rank,score[keep]])
            index=np.vstack([index,xyz[keep]])
            if len(rank)>1000000:
                idx=np.argpartition(rank,999999)[:1000000]
                index,rank=index[idx],rank[idx]
    return index,n,offset


def merge_stream(out,offset,n,arrays):
    if split_storage.enabled(out):
        return split_storage.merge_stream(out,offset,n,arrays)
    length=12*n
    if shutil.disk_usage(out).free<length+128*1024**2:
        raise OSError('Insufficient free space to retain fixed plus complete merged PLY')
    tmp=out/'merged.ply.tmp'
    with tmp.open('xb') as dst,(out/'scan.ply').open('rb') as src:
        dst.write(('ply\nformat binary_little_endian 1.0\ncomment metres Z up\n'
                   f'element vertex {n}\nproperty float x\nproperty float y\nproperty float z\nend_header\n').encode())
        start=dst.tell()
        src.seek(offset)
        shutil.copyfileobj(src,dst,length=4*1024**2)
        for xyz in arrays:
            xyz.astype('<f4',copy=False).tofile(dst)
        if dst.tell()-start!=length:
            raise IOError('Merged length mismatch')
    tmp.replace(out/'merged.ply')


class MobileScanner:
    """Feed controller ticks and one force=True capture per settled observation."""
    def __init__(self, model, data, out_dir):
        self.out = Path(out_dir)
        self.fixed,self.fixed_n,self.offset = fixed_index(self.out/'scan.ply')
        self.hash = digest(self.out/'scan.ply')
        report = json.loads((self.out/'run.json').read_text(encoding='utf8'))
        self.stops_only = report.get('profile')=='1/1' or bool(report.get('evidence_format'))
        ids=[s['id'] for s in report['stations']]
        if len(set(ids))!=len(ids) or 10 in ids or ids!=report.get('installed_ids',ids):
            raise ValueError('Station identifiers disagree or include retired S10')
        self.station_ids=ids
        self.support=SupportFilter(report)
        origins = [s['xyz'] for s in report['stations']]
        self.stations = cKDTree(origins) if origins else None
        self.sensor=from_report(report,replay=model is None)
        self.noise_profile=report.get('depth_noise_profile')
        self.camera = Exposure(model,data,sensor=self.sensor)
        self.frames,self.cloud,self.pixel,self.depth = [],[],[],[]
        self.raw_pixel,self.raw_depth,self.reasons = [],[],[]
        self.last = -np.inf
        self.n = self.dense = 0
        self.closed = None
        self.last_depth_mm = self.last_local_xyz = None

    def capture(self, t, estimated_pose, force=False):
        if self.closed is not None:
            raise RuntimeError('Mobile scanner already closed')
        t = float(t)
        odom = np.asarray(estimated_pose,dtype=float).copy()
        if odom.shape!=(3,) or not np.isfinite(odom).all() or not np.isfinite(t) or t<self.last:
            raise ValueError('Expected monotonic time and finite encoder pose')
        if not force and (self.stops_only or t-self.last<TRAVEL_PERIOD-1.e-6):
            return None
        self.last = t
        stride = 1
        grid = pixels(1)
        image = self.camera.full()
        self.last_depth_mm = image
        self.last_local_xyz = deproject(grid[image>0],image[image>0])
        self.dense += 1
        valid = int(np.count_nonzero(image))
        rays = grid.size
        pix,depth,local = foreground(grid,image,True)
        if self.noise_profile:
            # Keep the raw frame and navigation input unchanged. Only the cloud
            # uses the declared working interval on measured, quantized Z.
            low,high=np.rint(1000*np.asarray(self.sensor['range_m'])).astype(int)
            use=(depth>=low)&(depth<=high)
            outside=int((~use).sum())
            pix,depth,local=pix[use],depth[use],local[use]
        detail = 1
        directory=self.out/'depth'
        directory.mkdir(exist_ok=True)
        raw=directory/f'{len(self.frames):05d}.npy'
        with raw.open('xb') as fp:
            np.save(fp,image,allow_pickle=False)
        projected = world(local,odom)
        keep = interior(projected,self.stations)
        if self.support.enabled:
            original=int(keep.sum())
            keep &= self.support.keep(projected)
            rejected=original-int(keep.sum())
        pix,depth,local = pix[keep],depth[keep],local[keep]
        xyz = world(local,odom)
        frame = dict(t=t,forced=bool(force),rays=rays,valid=valid,foreground=len(xyz),
                     stride=stride,detail_stride=detail,depth_file='depth/'+raw.name,
                     depth_sha256=digest(raw),backend=self.camera.backend,
                     odometry=odom.tolist(),estimate=odom.tolist(),registration=dict(method='odometry'))
        if self.support.enabled:
            frame['gst_rejected']=rejected
        if self.sensor['variant']=='D435f':
            frame['projector_excluded']=self.camera.projector_excluded
        if self.noise_profile:
            frame.update(depth_losses=dict(self.camera.losses),outside_fusion_gate=outside)
        self._stage(frame,pix,depth)
        sample = np.linspace(0,len(xyz)-1,min(512,len(xyz)),dtype=int)
        result=dict(frame,points=xyz[sample].tolist())
        if self.noise_profile:
            # Optical exclusion counts belong to the audit, never the controller.
            result.pop('depth_losses')
            result.pop('projector_excluded')
        return result

    def _stage(self,frame,pix,depth,*,filter_depth=True):
        # Keep all foreground depths for the pose fit and independent audit.
        codes = (quality(pix,depth,bool(frame['detail_stride'])) if filter_depth
                 else np.zeros(len(pix),np.uint8))
        self.raw_pixel.append(pix)
        self.raw_depth.append(depth)
        self.reasons.append(codes)
        self.pixel.append(pix[codes==0])
        self.depth.append(depth[codes==0])
        frame.update(start=self.n,added=len(self.pixel[-1]),raw_count=len(pix),
                     raw_start=sum(map(len,self.raw_pixel))-len(pix))
        self.frames.append(frame)
        self.n += frame['added']

    def _register(self,windows):
        # Preserve explicit historic replay modes. New long trajectories use
        # disjoint measured map and camera folds with joint motion constraints.
        if windows is None and bundle.eligible(self.frames,self.pixel):
            groups=bundle.build_groups(self.out/'scan.ply',self.fixed_n,self.offset,self.hash)
            fit,q,details=bundle.register(self.frames,self.pixel,self.depth,groups)
            if fit['accepted']:
                self.n=0
                for i,(f,pose,detail) in enumerate(zip(self.frames,q,details,strict=True)):
                    if not detail['used']:
                        codes=self.reasons[i]
                        codes[codes==0]=5
                        self.pixel[i]=self.pixel[i][:0]
                        self.depth[i]=self.depth[i][:0]
                    f.update(estimate=pose.tolist(),registration=detail,
                             start=self.n,added=len(self.pixel[i]))
                    self.n+=f['added']
                return fit
            # Never combine rejected corrections with an unvalidated subset
            # of local windows. Preserve the original measured wheel trajectory.
            for f in self.frames:
                f.update(estimate=list(f['odometry']),registration=dict(method='odometry'))
            return dict(fit,accepted_frames=0,odometry_frames=len(self.frames),
                        fallback='unadjusted wheel estimates, drift possible')
        if digest(self.out/'scan.ply')!=self.hash:
            raise RuntimeError('Fixed scan changed during mobile acquisition')
        mode=windows if windows is not None else len(self.frames)>bundle.MAX_VIEWS
        fit=refine(self.fixed,self.frames,self.raw_pixel,self.raw_depth,windows=mode)
        fit.update(version='legacy-windows' if mode else 'legacy-joint',
                   selection='explicit replay' if windows is not None else 'outside bounded sequence profile')
        return fit

    def close(self,*,windows=None):
        if self.closed is not None:
            return self.closed
        fit=self._register(windows)
        self.cloud = [world(deproject(p,z),f['estimate']).astype('<f4')
                      for f,p,z in zip(self.frames,self.pixel,self.depth)]
        if self.support.enabled and any(not self.support.keep(p,final=True).all() for p in self.cloud):
            raise ValueError('Unresolved GST measurements after pose estimation')
        write_ply(self.out/'mobile.ply',*self.cloud)
        merge_stream(self.out,self.offset,self.fixed_n+self.n,self.cloud)
        pixels_out = np.concatenate(self.pixel) if self.pixel else np.empty(0,np.int32)
        depths_out = np.concatenate(self.depth) if self.depth else np.empty(0,np.uint16)
        path = self.out/'mobile_evidence.npz'
        codes = np.concatenate(self.reasons) if self.reasons else np.empty(0,np.uint8)
        with path.with_suffix('.tmp').open('wb') as f:
            np.savez(f,pixel=pixels_out,depth_mm=depths_out,
                     raw_pixel=np.concatenate(self.raw_pixel) if self.raw_pixel else pixels_out,
                     raw_depth_mm=np.concatenate(self.raw_depth) if self.raw_depth else depths_out,
                     reason=codes)
        path.with_suffix('.tmp').replace(path)
        sensor=self.sensor
        report = dict(fixed_points=self.fixed_n,mobile_points=self.n,
                      merged_points=self.fixed_n+self.n,frames=self.frames,
                      frame_count=len(self.frames),dense_stops=self.dense,
                      budget_points=None,travel_period_s=None if self.stops_only else TRAVEL_PERIOD,
                      stops_only=self.stops_only,registration_index=fit.get('index_counts',[len(self.fixed)])[0],
                      fixed_ids=self.station_ids,
                      trajectory_fit=fit,raw_points=len(codes),
                      retention=dict(zip(['retained','insufficient_support','depth_disagreement',
                                          'unstable_neighborhood','point_budget','pose_uncertain'],
                                          np.bincount(codes,minlength=5).tolist())),
                      sensor=sensor['model'],sensor_config=sensor,
                      mobile_profile=next(k for k,v in PROFILES.items() if v==sensor['variant']),
                      resolution=[W,H],fov_deg=sensor['fov_deg'],
                      intrinsics_px=[FX,FY,W/2-.5,H/2-.5],baseline_m=BASELINE,
                      range_m=sensor['range_m'],mount_floor_m=list(CAMERA),
                      sigma_ratio=sensor['sigma_ratio'],sigma_floor_m=sensor['sigma_floor_m'],
                      assumed_dropout=sensor['dropout'],source=sensor['datasheet_url'],
                      model_assumptions=dict(seed=1138,scale_sigma=.003,frame_sigma=.003,
                                             mount_sigma_m=.001,mount_angle_sigma_rad=.0015,
                                             stereo_occlusion_tolerance_m=.002,
                                             depth_quantization_m=.001),
                      provenance=f"Fixed vertices first. Then observed {sensor['variant']} pixels in capture order. "
                                 'Flat pixel v*width+u, axial depth_mm in mobile_evidence.npz. '
                                 'Input XY/yaw plus odometric ICP at close. Rejected fits use odometry. '
                                 'raw_pixel and raw_depth_mm keep pre-gate foreground. '
                                 'Reason 0 retained, 1 sparse, 2 depth, 3 unstable, 4 budget, '
                                 '5 pose_uncertain. trajectory_fit.version identifies the solver.',
                      limitations=['Assumed camera calibration and depth noise. No physical calibration.',
                                   sensor.get('response','Stereo visibility simulation. No projector or reflectance model.'),
                                   'Unvalidated poses retain noisy wheel odometry and may drift. '
                                   'False returns and missed surfaces remain possible.'],
                      sha256={f:digest(split_storage.output(self.out,f)) for f in
                              ('scan.ply','mobile.ply','merged.ply','mobile_evidence.npz')})
        if sensor['variant']=='D435f':
            report['projector_excluded']=sum(f.get('projector_excluded',0) for f in self.frames)
        if self.noise_profile:
            encoded=json.dumps(sensor,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
            report.update(depth_noise_profile=self.noise_profile,
                          sensor_config_sha256=hashlib.sha256(encoded).hexdigest())
            report['limitations'].append('Controlled indoor covariance proxy. No empirical loss calibration. '
                                         'Raw Z16 tails preserved. Fusion gate applied after image consensus.')
        if self.support.enabled:
            report['gst_filter']=dict(method='Estimated optical centers, conservative GST envelope',
                before_fit_margin_m=self.support.guard,after_fit_margin_m=self.support.margin,
                rejected_before_foreground=sum(f.get('gst_rejected',0) for f in self.frames),
                remaining_in_final_envelope=0,
                limitation='Nearby object points can be excluded. Odometry drift beyond allowance possible.')
        dest = self.out/'fusion.json'
        tmp = dest.with_suffix('.tmp')
        tmp.write_text(json.dumps(report,indent=2,allow_nan=False),encoding='utf8')
        tmp.replace(dest)
        self.closed = report
        return report
