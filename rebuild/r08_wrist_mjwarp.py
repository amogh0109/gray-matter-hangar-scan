"""Optional, isolated MR130 optical ray backend using official MuJoCo Warp 4.2.

Only construct Exposure in the physics worker, after mj_forward. The worker owns
the model and keeps the scene still throughout full(). Never share _Rays or its
state with processing. No engine substitution on an unsupported device.
"""
import numpy as np

from . import r08_optical as optical


class _Rays:
    """Rigid single-world copy, same optical groups and shell exclusion as CPU."""

    def __init__(self, model, data, shell, device):
        import warp as wp
        import mujoco_warp as mjw
        from mujoco_warp._src.types import vec6

        if model.nflex or model.geom('r08_mr130').id != shell:
            raise ValueError('Expected rigid R08 scene with MR130 shell')
        self.wp, self.mjw = wp, mjw
        self.device = wp.get_device(device)
        if device != 'cpu' and not self.device.is_cuda:
            raise RuntimeError('Explicit CUDA device required except for CPU checks')
        self.groups = model.geom_group.copy()
        self.mask = vec6(1, 0, 0, 1, 0, 0)
        self.navigation_mask = vec6(1, 0, 0, 0, 0, 0)
        self.capacity = 32 * optical.W
        self.count = 0
        with wp.ScopedDevice(self.device):
            self.m = mjw.put_model(model)
            self.d = mjw.put_data(model, data)
            # Group exclusion is per geom. Excluding the tool body would also
            # remove the bracket, including its moving strain relief.
            visible = self.groups.copy()
            visible[shell] = 5
            self.m.geom_group.assign(visible)
            self.rc = mjw.create_render_context(
                model, enabled_geom_groups=[0, 3], enable_backface_culling=False,
                use_textures=False, backend='warp')
            self.origin = wp.empty(self.capacity, dtype=wp.vec3)
            self.direction = wp.empty(self.capacity, dtype=wp.vec3)
            self.exclude = wp.full(self.capacity, -1, dtype=wp.int32)
            self.dist = wp.empty(self.capacity, dtype=wp.float32)
            self.ids = wp.empty(self.capacity, dtype=wp.int32)
            self.normals = wp.empty(self.capacity, dtype=wp.vec3)

    def refit(self, model, data):
        if not np.array_equal(model.geom_group, self.groups):
            raise RuntimeError('Optical group change requires rebuilding the wrist backend')
        # Both refit_scene_bvh and rays read these two fields. MuJoCo 4.2
        # geom_xquat and mjw.put_data agree on scalar-first component order.
        # Copy the post-forward transforms of ALL geoms on each exposure.
        with self.wp.ScopedDevice(self.device):
            self.d.geom_xpos.assign(np.ascontiguousarray(data.geom_xpos[None], dtype=np.float32))
            self.d.geom_xquat.assign(np.ascontiguousarray(data.geom_xquat[None], dtype=np.float32))
            self.mjw.refit_bvh(self.m, self.d, self.rc)
        self.count = 0

    def __call__(self, origin, directions):
        return self.cast(origin, directions, self.mask, 3.4)

    def navigation(self, origin, directions, far):
        """S300 scene-only mask and its own documented maximum range."""
        return self.cast(origin, directions, self.navigation_mask, far)

    def cast(self, origin, directions, mask, cutoff):
        n = len(directions)
        if not 0 < n <= self.capacity or directions.shape != (n, 3):
            raise ValueError('Unexpected optical ray batch')

        def view(a):
            return a[:n].reshape((1, n))

        with self.wp.ScopedDevice(self.device):
            self.origin[:n].fill_(self.wp.vec3(*origin))
            self.direction[:n].assign(np.ascontiguousarray(directions, dtype=np.float32))
            self.mjw.rays(self.m, self.d, view(self.origin), view(self.direction),
                          mask, True, self.exclude[:n], view(self.dist), view(self.ids),
                          view(self.normals), rc=self.rc)
            # No geom IDs, normals, BVH, scene poses or raw intersections leave
            # the optical stage. Match the receiver's double precision arithmetic.
            dist = self.dist[:n].numpy().astype(np.float64)
        self.count += n
        # CPU uses a 3.4 m broad-phase cutoff. Both qualified optical paths
        # are shorter than this, including projector displacement and field edges.
        dist[dist > cutoff] = -1.
        return dist


class Exposure(optical.Exposure):
    """Explicit opt-in, never selected by the existing CPU or legacy warp token."""

    def __init__(self, model, data, site='mr130_optical', seed=1808,
                 backend='mujoco_warp', *, device='cuda:0'):
        if backend != 'mujoco_warp':
            raise ValueError('Use the explicit mujoco_warp backend')
        super().__init__(model, data, site, seed, backend='mujoco')
        self.backend = self.requested_backend = backend
        self._rays = _Rays(model, data, self.shell, device)

    def _tracer(self):
        self._rays.refit(self.m, self.d)
        return self._rays

    def full(self):
        from importlib.metadata import version
        # Reuse the entire native CPU optics pipeline. Only _tracer dispatches
        # differently. Includes stationarity, projector depth test and noise.
        image, ledger = super().full()
        if self._rays.count != optical.W * optical.H + ledger['receiver_in_range']:
            raise RuntimeError('Incomplete MR130 two-path trace')
        ledger.update(ray_engine='mujoco_warp.rays', ray_count=self._rays.count,
                      mujoco_warp_version=version('mujoco-warp'),
                      warp_version=version('warp-lang'), ray_device=str(self._rays.device))
        return image, ledger


def _check(device='cpu'):
    """Bounded ray parity on a bench only. No object asset or saved acquisition."""
    from itertools import product
    from time import perf_counter
    import xml.etree.ElementTree as ET
    import mujoco as mj
    from . import r08_robot as robot, r08_mount as mount

    # A calibration slab, foreground bar and invisible contact helpers, plus the
    # actual moving Robotnik, UR12e and wrist. No replacement robot geometry.
    root = ET.fromstring('<mujoco><compiler angle="radian" fusestatic="false"/>'
                         '<option integrator="implicitfast"/><asset/><worldbody/></mujoco>')
    world = root.find('worldbody')
    vertices = ' '.join(str(c) for v in product((-2.,2.),(-2.,2.),(-.02,0.)) for c in v)
    ET.SubElement(root.find('asset'),'mesh',name='bench',vertex=vertices)
    ET.SubElement(world,'geom',type='mesh',mesh='bench',pos='0 0 -.33',group='0')
    ET.SubElement(world,'geom',type='box',pos='.49 .159 .49',size='.12 .015 .002',group='0')
    for group in ('4','5'):
        ET.SubElement(world,'geom',type='box',pos='0 0 .7',size='2 2 .01',group=group)
    robot.add_robot(root,[0.,0.],driven=True,mobile_profile=robot.SAFETY)
    robot.add_arm(root,tool=mount.attach)
    model = mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    data = mj.MjData(model)
    robot.set_q(model,data,robot.STOW)
    mj.mj_forward(model,data)
    shell = model.geom('r08_mr130').id
    start = perf_counter()
    sensor = Exposure(model,data,device=device)
    adapter = sensor._tracer()
    adapter(np.array([0.,0.,1.]),np.array([[0.,0.,-1.]]))
    print('warmup_s',round(perf_counter()-start,4))
    reference = optical.Exposure._tracer(sensor)
    mask = int(model.geom_group[shell])
    times = np.zeros(2)
    probes = 0
    peak = 0.

    def compare(origin, dirs):
        nonlocal probes, peak
        try:
            model.geom_group[shell] = 5
            start = perf_counter()
            expected = reference(origin,dirs)
            times[0] += perf_counter()-start
        finally:
            model.geom_group[shell] = mask
        start = perf_counter()
        got = adapter(origin,dirs)
        times[1] += perf_counter()-start
        probes += len(got)
        expected[expected>3.4] = -1
        delta = np.abs(got-expected)
        peak = max(peak, float(np.max(delta)))
        if not np.isfinite(delta).all() or peak > 5e-5:
            i = np.argmax(delta)
            raise AssertionError(('bench parity',i,expected[i],got[i],peak))
        return got

    # Isolated direction probes only. Exercise receiver, projector, shell mask,
    # current rig occlusion and stale-transform negative control after refit.
    u,v = np.meshgrid(np.linspace(-.25,.25,65),np.linspace(-.19,.19,47))
    directions = np.column_stack((u.ravel(),v.ravel(),np.ones(u.size)))
    norm = np.linalg.norm(directions,axis=1)
    for k in range(2):
        if k:
            data.joint('mobile_x').qpos[0] = -1.10
            data.joint('mobile_yaw').qpos[0] = -.22
            data.joint(robot.JOINTS[-1]).qpos[0] = .63
            mj.mj_forward(model,data)
        adapter.refit(model,data)
        site = data.site('mr130_optical')
        eye = site.xpos.copy()
        rot = site.xmat.reshape(3,3)
        z = compare(eye, (directions/norm[:,None])@rot.T)/norm
        valid = (z >= optical.NEAR) & (z <= optical.FAR)
        delta = directions[valid]*z[valid,None]
        baseline = optical.PRJ['baseline_m']
        delta[:,0] -= baseline
        length = np.linalg.norm(delta,axis=1)
        light = compare(eye+rot[:,0]*baseline,(delta/length[:,None])@rot.T)
        shadow = np.abs(light-length)>=.00025
        if not k and (valid.all() or not shadow.any() or shadow.all()):
            raise AssertionError('Missing foreground or projector shadow control')
        print('pose',k,'receiver_probes',len(z),'in_range',int(valid.sum()),
              'blocked_projector_paths',int(shadow.sum()))
        tool = data.body('r08_tool0')
        p = tool.xpos+rot@[.034,0.,.10]
        ray = np.ascontiguousarray(-rot[:,2][None,:])
        if not 0. < compare(p,ray)[0] < .11:
            raise AssertionError('Co-mounted bracket missing')
        if not k:
            old = (p,ray)
        elif 0. < compare(*old)[0] < .11:
            raise AssertionError('Stale bracket remained in old position')
    print('device',device,'rays',probes,'max_error_um',round(peak*1e6,4),
          'mj_multiRay_ms',round(times[0]*1000,3),'mjwarp_rays_ms',round(times[1]*1000,3))

    # Exercise one complete native batch as a bench probe, including separate
    # projector directions derived from each backend's own receiver distances.
    from scipy.spatial.transform import Rotation
    data.qpos[:] = 0.
    robot.set_q(model,data,robot.STOW)
    mj.mj_forward(model,data)
    site = data.site('mr130_optical')
    R = site.xmat.reshape(3,3)
    eye = site.xpos + R@sensor.dt
    R = R@sensor.dr
    pr = optical.PRJ
    source = eye + R[:,0]*pr['baseline_m']
    projector = Rotation.from_euler('y',-pr['inward_deg'],degrees=True).as_matrix()
    limits = np.tan(np.deg2rad(pr['fov_deg'])*.5)
    start = (optical.H//2-16)*optical.W
    uv = optical.slopes()[start:start+32*optical.W]
    v = np.column_stack((uv,np.ones(len(uv))))
    norm = np.linalg.norm(v,axis=1)
    directions = (v/norm[:,None])@R.T

    def batch(ray):
        z = ray(eye,directions)/norm
        j = np.flatnonzero((z>=optical.NEAR)&(z<=optical.FAR))
        delta = v[j]*z[j,None]
        delta[:,0] -= pr['baseline_m']
        pv = delta@projector
        length = np.linalg.norm(delta,axis=1)
        light = ray(source,(delta/length[:,None])@R.T)
        seen = (np.abs(pv[:,:2])<=limits*pv[:,2,None]).all(axis=1)&(np.abs(light-length)<.00025)
        return z, j, seen

    try:
        model.geom_group[shell] = 5
        start = perf_counter()
        z0, j0, seen0 = batch(reference)
        cpu_s = perf_counter()-start
    finally:
        model.geom_group[shell] = mask
    start = perf_counter()
    z1, j1, seen1 = batch(sensor._tracer())
    warp_s = perf_counter()-start
    np.testing.assert_array_equal(j0,j1)
    np.testing.assert_array_equal(seen0,seen1)
    np.testing.assert_allclose(z0[j0],z1[j1],rtol=0,atol=5e-5)
    print('native_batch',len(z1),'in_range',len(j1),'visible',int(seen1.sum()),
          'max_axial_error_um',round(np.max(np.abs(z0[j0]-z1[j1]))*1e6,4),
          'cpu_ms',round(cpu_s*1000,3),'warp_ms_incl_refit',round(warp_s*1000,3))
    # Rejection occurs before full-frame image work.
    data.joint('mobile_x').qvel[0] = .1
    mj.mj_forward(model,data)
    try:
        sensor.full()
    except RuntimeError as exc:
        if 'not stationary' not in str(exc):
            raise
    else:
        raise AssertionError('Moving exposure was not refused')


if __name__=='__main__':
    import argparse
    parser = argparse.ArgumentParser(description='Isolated MR130 ray probes only')
    parser.add_argument('--device',choices=['cpu','cuda:0'],default='cpu')
    _check(parser.parse_args().device)
