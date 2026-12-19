"""Physics-only boundary for MuJoCo stationary lidar acquisition."""
from pathlib import Path
import io
import struct

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation
import trimesh

from .engine_registration import Observation


HANGAR = Path(__file__).resolve().parents[1] / 'public/models/Hangar_model.stl'


def stl_bytes(path):
    """Normalize ASCII uploads for MuJoCo's binary STL loader. No pose changes."""
    raw = Path(path).read_bytes()
    if len(raw) >= 84 and len(raw) == 84 + 50 * struct.unpack_from('<I', raw, 80)[0]:
        return raw
    if not raw.lstrip().lower().startswith(b'solid'):
        raise ValueError('Expected a complete binary or ASCII STL in metres')
    mesh = trimesh.load_mesh(io.BytesIO(raw), file_type='stl', process=False)
    if mesh.is_empty or not np.isfinite(mesh.vertices).all():
        raise ValueError('Invalid ASCII triangle mesh')
    return mesh.export(file_type='stl')


def model_from_meshes(meshes, fixtures=None):
    assets, declarations, geoms = {}, [], []
    for name, raw in meshes.items():
        filename = name + '.stl'
        assets[filename] = raw
        declarations.append(f'<mesh name="{name}" file="{filename}" inertia="shell"/>')
        geoms.append(f'<geom name="{name}" type="mesh" mesh="{name}" group="0"/>')
    bodies = ''
    if fixtures is not None:
        defs, bodies, files = fixtures
        declarations.append(defs)
        assets.update(files)
    xml = ('<mujoco><compiler fusestatic="false"/><asset>' + ''.join(declarations)
           + '</asset><worldbody>' + ''.join(geoms) + bodies + '</worldbody></mujoco>')
    return mj.MjModel.from_xml_string(xml, assets)


def scene(path, layout, hardware):
    model = model_from_meshes({'hangar': stl_bytes(HANGAR), 'object': stl_bytes(path)},
                              hardware.mjcf_parts(layout))
    return model


def world_mesh(model, data, i):
    """MuJoCo recenters mesh assets. Apply the compiled geom transform once."""
    mid = model.geom_dataid[i]
    v, f = model.mesh_vertadr[mid], model.mesh_faceadr[mid]
    vertices = model.mesh_vert[v:v+model.mesh_vertnum[mid]].astype(float)
    vertices = vertices @ data.geom_xmat[i].reshape(3, 3).T + data.geom_xpos[i]
    return vertices, model.mesh_face[f:f+model.mesh_facenum[mid]].astype(np.int64)


class Rays:
    """Each concurrent worker has independent scratch data for the shared model."""

    def __init__(self, model):
        self.model = model
        self.data = mj.MjData(model)
        mj.mj_forward(model, self.data)

    def trace(self, origin, directions, exclude=-1):
        n = len(directions)
        ids = np.empty(n, np.int32)
        distances = np.empty(n)
        if n:
            mj.mj_multiRay(self.model, self.data, np.ascontiguousarray(origin, dtype=float),
                           np.ascontiguousarray(directions, dtype=float).ravel(),
                           None, True, exclude, ids, distances, None, n, 200.)
        # No geometry identity crosses the simulation boundary.
        return distances


def rig(stations, seed):
    """Mounting tolerances are simulated here only. Registration sees ranges."""
    setup = []
    for station in stations:
        rng = np.random.default_rng([seed, station['id'], 0])
        flip = np.diag([1., -1., -1.]) if station['inverted'] else np.eye(3)
        alignment = Rotation.from_rotvec(rng.uniform(-.0015, .0015, 3)).as_matrix()
        setup.append((station['id'], np.array(station['xyz']) + rng.uniform(-.003, .003, 3),
                      alignment @ flip))
    return setup


def raster(config, profile, stride):
    columns, rows = config['profiles'][profile]
    step = 2 * np.pi / columns
    az = np.arange(stride//2, columns, stride) * step
    el = np.deg2rad(config['fov_deg']['elevation'][0]) + (np.arange(stride//2, rows, stride)+.5)*step
    return az, el


def measure(rays, setup, config, grid, seed, exclude=-1):
    """Fire real MuJoCo rays on a native angular grid or preview subset."""
    sid, origin, rotation = setup
    az, el = grid
    noise = config['noise']
    rng = np.random.default_rng([seed, sid, 1])
    bias = rng.uniform(-noise['range_error_m'], noise['range_error_m'])
    angular = np.deg2rad(noise['angular_sigma_arcsec'] / 3600)
    near, far = config['range_m']
    ranges = np.empty((len(az), len(el)), dtype='<f4')
    for start in range(0, len(az), 64):
        out = ranges[start:start+64]
        a = az[start:start+64, None] + rng.normal(0, angular, out.shape)
        e = el[None, :] + rng.normal(0, angular, out.shape)
        dirs = np.stack((np.cos(a)*np.cos(e), np.sin(a)*np.cos(e), np.sin(e)), axis=2)
        d = rays.trace(origin, dirs.reshape(-1, 3) @ rotation.T, exclude).reshape(out.shape)
        valid = (d >= near) & (d <= far)
        sigma = np.interp(d, [10., 25.], [noise['range_sigma_m_10m'], noise['range_sigma_m_25m']])
        sigma += np.maximum(0, d-25) * noise['extra_point_error_m_per_m_beyond_25']
        d += bias + rng.normal(0, sigma)
        valid &= ((d >= near) & (d <= far) &
                  (rng.random(out.shape) >= noise['assumed_dropout_fraction']))
        out[:] = np.where(valid, d, np.nan)
    return Observation(az, el, ranges)
