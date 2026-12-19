"""Physics only. Continuous contact guard for the planar MuJoCo Kairos tree.

No geometry, clearances or pose queries are returned to the controller. A
blocked interval terminates the experiment. The log is for replay only.
"""
import hashlib
import math
import struct

import igl
import ipctk as ipc
import mujoco as mj
import numpy as np

from .engine_contacts import intersection
from .engine_scene import world_mesh
from .mobile_rig import BASE, RADIUS, WHEELS

FLOOR_TOL = 2e-6      # compiled hangar floor roundoff, metres
EPS = 1e-8            # positive narrow-phase clearance, metres
TIME_TOL = 1e-7       # seconds, unresolved intervals still stop


class MotionEvidence:
    """Write bounded, sequential physics evidence separately from planner inputs."""
    row = struct.Struct('<9dB')

    def __init__(self, stream, m, d, stats):
        self.stream = stream
        self.digest = hashlib.sha256()
        self.info = stats['trace'] = dict(file='mobile-physics-motion.bin',
            format='<9dB', fields='time_s, qpos[7], sphere_margin_m, result',
            result=['start','sphere clear','mesh clear','collision','unresolved'],
            base_xyz=m.body(BASE).pos.tolist(), base_quat=m.body(BASE).quat.tolist(),
            terminal='Last row is attempted endpoint. See stop_fraction for actual stop.',
            rows=0)
        self.add(d.time,d.qpos,0.,0)

    def add(self, t, q, margin, code):
        raw = self.row.pack(t,*q,margin,code)
        self.digest.update(raw)
        self.stream.write(raw)
        self.info['rows'] += 1

    def finish(self):
        self.stream.flush()
        self.info['sha256'] = self.digest.hexdigest()


def _subset(vertices, faces, lo, hi):
    triangles = vertices[faces]
    return faces[((triangles.max(1) >= lo) & (triangles.min(1) <= hi)).all(1)]


def _compact(faces):
    keys, inverse = np.unique(faces, return_inverse=True)
    return keys, inverse.reshape(-1, 3).astype(np.int32)


def _chord_clear(a, b, fixed, faces, margin):
    """IPC vertex/face and edge/edge CCD across two patches, no self-pairs."""
    at = np.asfortranarray(np.vstack([a, fixed]))
    end = np.asfortranarray(np.vstack([b, fixed]))
    edges = np.asfortranarray(igl.edges(faces), dtype=np.int32)
    mesh = ipc.CollisionMesh(at, edges, np.asfortranarray(faces))
    mesh.can_collide = ipc.make_vertex_patches_filter(
        (np.arange(len(at)) >= len(a)).astype(np.int32))
    # Additive CCD assumes initial separation. If within the arc
    # allowance already, refine with a smaller bound instead.
    near = ipc.NormalCollisions()
    near.build(mesh, at, 2*margin, broad_phase=ipc.LBVH())
    if len(near):
        return False
    safe = ipc.compute_collision_free_stepsize(
        mesh, at, end, margin, ipc.LBVH(),
        ipc.AdditiveCCD(max_iterations=128))
    return safe == 1.


def _first_blocked(vertices, moving_faces, static, arc_bound, duration, stats):
    """Return a conservative time bracket and an optional CGAL witness.

    vertices(u) uses MuJoCo forward kinematics on interpolated joint angles.
    A material point's deviation from its endpoint chord is bounded by
    max |p''| / 8, also valid for every barycentric combination on a face.
    Additive CCD may conservatively reject a clear chord. Subdivide before
    reporting it. An unresolved leaf is never silently treated as clear.
    """
    fixed, ff = static
    start, end = vertices(0.), vertices(1.)
    margin = arc_bound + EPS
    lo = np.minimum(start.min(0), end.min(0))-margin
    hi = np.maximum(start.max(0), end.max(0))+margin
    ff = _subset(fixed, ff, lo, hi)
    if not len(ff):
        return None
    ids, ff = _compact(ff)
    fixed = fixed[ids]
    lo, hi = fixed.min(0)-margin, fixed.max(0)+margin
    vmin = np.minimum(start, end)[moving_faces].min(1)
    vmax = np.maximum(start, end)[moving_faces].max(1)
    relevant = moving_faces[((vmax >= lo) & (vmin <= hi)).all(1)]
    if not len(relevant):
        return None
    ids, mf = _compact(relevant)
    faces = np.vstack([mf, ff+len(ids)])
    # The clipped meshes may be open. Do not run a winding/containment
    # query on them. Whole-volume containment is tested at launch.
    def witness(v):
        return intersection((v, mf), (fixed, ff), inside=(False, False))

    def visit(u, v, a, b, depth):
        slack = arc_bound*(v-u)**2 + EPS
        lower = np.minimum(a.min(0), b.min(0))-slack
        upper = np.maximum(a.max(0), b.max(0))+slack
        if (lower > fixed.max(0)).any() or (upper < fixed.min(0)).any():
            return None
        if slack <= .001 or depth >= 24:
            stats['ipc_queries'] += 1
            if _chord_clear(a, b, fixed, faces, slack):
                return None
        mid = (u+v)/2
        c = vertices(mid)[ids]
        if (v-u)*duration <= TIME_TOL or depth >= 32:
            # The positive distance guard can trip a few nanometres
            # before the first intersection. Look up to 1 us farther
            # along the *attempted* step for a witness. Never advance
            # the stopped rover past u, even if the probe is clear.
            for when in (u, mid, v, *(min(1., v+k*TIME_TOL/duration)
                                      for k in (1, 2, 4, 8, 10))):
                points = vertices(when)[ids]
                hit = witness(points)
                if hit is not None:
                    return u, max(v,when), when, hit[0], 'swept '+hit[1], True
            # Representative location only. No claim of physical contact.
            _, _, near = igl.point_mesh_squared_distance(c, fixed, ff)
            xyz = near[np.argmin(np.linalg.norm(near-c, axis=1))]
            return u, v, u, xyz, 'Swept clearance unresolved', False
        return (visit(u, mid, a, c, depth+1)
                or visit(mid, v, c, b, depth+1))

    initial = witness(start[ids])
    if initial is not None:
        return 0., 0., 0., initial[0], 'initial '+initial[1], True
    return visit(0., 1., start[ids], end[ids], 0)


class Sweep:
    """External contact only. The base and four wheels form one robot."""
    def __init__(self, m, d):
        self.model = m
        self.scratch = mj.MjData(m)
        self.fixed = []
        self.mobile = []
        self.radius = 0.
        self.origin = d.body(BASE).xpos.copy()-np.r_[d.qpos[:2], 0.]
        self.origin[2] = .35
        expected = ['mobile_x','mobile_y','mobile_yaw']+[
            'mobile_'+w+'_wheel' for w in WHEELS]
        if m.nq != 7 or [m.joint(i).name for i in range(m.njnt)] != expected:
            raise ValueError('Sweep needs the verified planar joint tree')
        base = d.body(BASE).xpos
        vertices, faces, offset, floor = [], [], 0, 0
        for i in range(m.ngeom):
            name = m.geom(i).name
            # Duplicate solver partitions. Full hangar triangles below
            # cover walls and stairs as well as interior protrusions.
            if name.startswith('hangar_wall_') or name == 'hangar_stairs':
                continue
            if m.geom_type[i] != mj.mjtGeom.mjGEOM_MESH:
                raise ValueError('Unregistered contact shape '+name)
            v, f = world_mesh(m, d, i)
            if name.startswith('mobile_'):
                body = int(m.geom_bodyid[i])
                joint = m.body_jntadr[body]
                pivot = d.xpos[body]
                local = (v-pivot) @ d.xmat[body].reshape(3,3)
                wheel = m.body(body).name != BASE
                if wheel:
                    # Wheel spins about local Y. Planar motion preserves
                    # axle height, so only the nominal deck can be seated.
                    rim = np.linalg.norm(local[:,[0,2]], axis=1).max()
                    if joint < 3 or abs(pivot[2]-RADIUS)>EPS or rim > RADIUS+EPS:
                        raise ValueError('Unverified wheel ground envelope')
                elif v[:,2].min() <= FLOOR_TOL:
                    raise ValueError('Non-wheel component reaches the floor')
                r = np.linalg.norm(local, axis=1).max()
                center = self.origin + np.r_[d.qpos[:2], 0.]
                radius = (np.linalg.norm(pivot-center)+r if wheel else
                          np.linalg.norm(v-center, axis=1).max())
                self.radius = max(self.radius, float(radius))
                self.mobile.append((name, body, local, f, joint if wheel else None,
                                    np.linalg.norm(pivot-base), r))
                continue
            if name == 'hangar':
                seats = (np.abs(v[f,2]) <= FLOOR_TOL).all(1)
                floor = int(seats.sum())
                f = f[~seats]
            if not len(f):
                continue
            self.fixed.append((name, v, f))
            vertices.append(v)
            faces.append(f+offset)
            offset += len(v)
        filtered = any(part[0]=='mobile_rgbd_nir' for part in self.mobile)
        if len(self.mobile) != 12+int(filtered) or not floor:
            raise ValueError('Incomplete rover or hangar floor mesh')
        self.lo = np.array([v.min(0) for _,v,_ in self.fixed])
        self.hi = np.array([v.max(0) for _,v,_ in self.fixed])
        self.world = np.vstack(vertices), np.vstack(faces)
        self.tree = igl.AABB()
        self.tree.init(*self.world)
        self.stats = dict(method='MuJoCo FK + libigl AABB + IPC AdditiveCCD + CGAL',
                          ipctk=ipc.__version__, moving=len(self.mobile), stationary=len(self.fixed),
                          deck_faces=floor, deck_tolerance_m=FLOOR_TOL, radius_m=self.radius,
                          motion='linear planar joint increments, unwrapped wheel angles',
                          intervals=0, near_intervals=0, ipc_queries=0, time_tolerance_s=TIME_TOL)

    def launch(self, d):
        """CGAL on full triangles including IMU and omitted solver partitions."""
        center = self.origin + np.r_[d.qpos[:2],0.]
        if self.tree.squared_distance(*self.world,center[None,:])[0][0] > (self.radius+EPS)**2:
            # If fully enclosed in a large object, its surfaces may be far.
            # Test containment once even when every triangle is far away.
            for name, v, f in self.fixed:
                if name == 'hangar':
                    continue
                if (center >= v.min(0)).all() and (center <= v.max(0)).all():
                    if abs(igl.winding_number(v,f,center[None,:]).item()) > .5:
                        return [dict(parts=[self.mobile[0][0],name],time=float(d.time),
                                     xyz=center.tolist(),kind='contained mobile envelope')]
            return []
        events = []
        for name, *_ in self.mobile:
            part = world_mesh(self.model, d, self.model.geom(name).id)
            lo, hi = part[0].min(0), part[0].max(0)
            for j in np.flatnonzero(((self.hi >= lo) & (self.lo <= hi)).all(1)):
                other, v, f = self.fixed[j]
                hit = intersection(part, (v,f), inside=(False,False) if other=='hangar' else None)
                if hit is not None:
                    events.append(dict(parts=[name,other],time=float(d.time),
                                       xyz=hit[0].tolist(),kind='launch '+hit[1]))
        return events

    def check(self, a, b, t0, t1, trace=None):
        self.margin = 0.
        try:
            events, holds, fraction = self._check(a, b, t0, t1)
        except (ValueError, MemoryError, RuntimeError, FloatingPointError) as exc:
            # A solver or malformed mesh failure must not admit any motion.
            events, fraction = [], 0.
            holds = [dict(parts=[BASE,'environment'],time=t0,step_s=[t0,t1],
                          interval_s=[t0,t1],xyz=(self.origin+np.r_[a[:2],0.]).tolist(),
                          confirmed=False,kind='Sweep failed closed: '+str(exc))]
        if events or holds:
            self.stats['stop_fraction'] = fraction
        if trace:
            code = 3 if events else 4 if holds else 1 if self.margin>0 else 2
            trace.add(t1,b,self.margin,code)
        return events, holds, fraction

    def _check(self, a, b, t0, t1):
        """Check one integrated interval. Return events, holds and safe stop fraction."""
        if not (t1>t0 and np.isfinite(a).all() and np.isfinite(b).all()):
            raise ValueError('Invalid physics interval')
        self.stats['intervals'] += 1
        center = self.origin.copy()
        center[:2] += .5*(a[:2]+b[:2])
        reach = self.radius + .5*math.hypot(*(a[:2]-b[:2])) + EPS
        dist2 = self.tree.squared_distance(*self.world, center[None,:])[0][0]
        if not np.isfinite(dist2):
            raise ValueError('Invalid distance to environment')
        self.margin = math.sqrt(dist2)-reach
        self.stats['minimum_sphere_margin_m'] = min(
            self.stats.get('minimum_sphere_margin_m',math.inf),self.margin)
        if self.margin > 0:
            return [], [], 1.
        self.stats['near_intervals'] += 1
        candidates = np.flatnonzero(((self.hi >= center-reach) & (self.lo <= center+reach)).all(1))
        delta = b-a
        yaw = abs(delta[2])
        records = []
        for name, body, local, f, wheel, offset, r in self.mobile:
            def pose(u):
                data = self.scratch
                data.qpos[:] = a+u*delta
                mj.mj_kinematics(self.model, data)
                return local @ data.xmat[body].reshape(3,3).T + data.xpos[body]

            # Translation is linear. The wheel center follows base yaw and
            # the wheel mesh also rotates relative to its moving center.
            spin = 0. if wheel is None else abs(delta[wheel])
            arc = (offset*yaw**2 + r*(yaw+spin)**2)/8.
            for j in candidates:
                other, v, faces = self.fixed[j]
                result = _first_blocked(pose, f, (v, faces), arc, t1-t0, self.stats)
                if result is None:
                    continue
                lo, hi, at, point, kind, confirmed = result
                event = dict(parts=[name, other], xyz=point.tolist(), kind=kind,
                             time=t0+at*(t1-t0), step_s=[t0,t1],
                             interval_s=[t0+lo*(t1-t0),t0+hi*(t1-t0)],
                             confirmed=confirmed, detector='IPC + CGAL')
                records.append((lo, hi, event))
        if not records:
            return [], [], 1.
        # Never report later predicted contacts as executed after a stop.
        stop = min(x[0] for x in records)
        end = min(x[1] for x in records)
        first = [e for lo, _, e in records if lo <= end]
        return ([e for e in first if e['confirmed']],
                [e for e in first if not e['confirmed']], stop)
