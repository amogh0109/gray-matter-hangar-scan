"""Quantitative research on a prospective 2490; no profiler acquisition."""
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from rebuild.r08_robot import Robot
from rebuild.r08_mount import attach,TOOL_T_OPTICAL
from rebuild.r09_store import measured
from research.industrial.release09.footprint_bench import aperture,measure_footprints

ROOT=Path('F:/GrayMatter-runs')
JOB=ROOT/'r09-deficiency-validation-20261218'
EARLIER=ROOT/'r09-strip-validation-20261218'
RATE=370.
POINTS=1920
MAX_RADIAL=float(np.hypot(1.875,1.))


def load(path):
    return json.loads(path.read_bytes())


def stats(a):
    return dict(zip(('min','median','p95','max'),map(float,np.quantile(a,[0,.5,.95,1]))))


def recorded_trajectory():
    m=load(JOB/'motion.json')
    # Read only actual encoder measurements and their timestamps. Base
    # position/yaw comes from the recorded controller state estimates.
    trace=m['trace']
    time=np.array([x['time'] for x in trace])
    enc=np.array([x['encoders'] for x in trace])
    arm=np.array([x['mode']=='arm' for x in trace])
    estimates=m['estimates']
    et=np.array([x['t'] for x in estimates])
    robot=Robot(tool=attach,tool_T_optical=TOOL_T_OPTICAL)
    speed=[]
    angular=[]
    arcs=[]
    duration=0.
    segments=[]
    for plan in m['arm_plans']:
        if plan['motion']!='strip':
            continue
        start=plan['t']
        end=start+plan['path']['duration_s']
        pose=estimates[np.searchsorted(et,start+1.e-8,'right')-1]['pose']
        select=(time>=start-1.e-8)&(time<=end+1.e-8)&arm
        t,q=time[select],enc[select]
        flange=np.array([robot.fk(a,pose,optical=False) for a in q])
        optical=np.array([robot.fk(a,pose,optical=True) for a in q])
        dr=np.diff(flange[:,:3,3],axis=0)
        dt=np.diff(t)
        v=np.linalg.norm(dr,axis=1)/dt
        w=Rotation.from_matrix(flange[1:,:3,:3]@flange[:-1,:3,:3].transpose(0,2,1)).magnitude()/dt
        camera_delta=np.diff(optical[:,:3,3],axis=0)
        local=np.einsum('nj,njk->nk',camera_delta,optical[:-1,:3,:3])
        # Current MR130 camera axes are a reference for hypothetical line
        # orientation, not a claimed Gocator hand-eye transform.
        travel=np.abs(local[:,:2]).sum(0)
        length=np.linalg.norm(dr,axis=1).sum()
        speed.extend(v)
        angular.extend(w)
        arcs.append([length,*travel])
        duration+=t[-1]-t[0]
        segments.append(dict(start_s=start,encoder_samples=len(t),sampled_time_s=float(t[-1]-t[0]),
                             flange_arc_m=float(length),reference_cross_sweep_xy_m=travel.tolist(),
                             flange_speed_m_s=stats(v),flange_angular_rad_s=stats(w)))
    speed=np.array(speed)
    angular=np.array(angular)
    # Offset L is explicitly an unknown candidate mounting sensitivity,
    # not a chosen Gocator optical datum.
    bounds={}
    for lever in (0.,.15):
        effective=speed+(MAX_RADIAL+lever)*angular
        bounds[str(lever)]=dict(point_speed_bound_m_s=stats(effective),
            profile_motion_bound_mm=stats(1000*effective/RATE),
            max_sync_error_ms_for_0_5mm=float(.5/effective.max()),
            max_sync_error_ms_for_0_3mm=float(.3/effective.max()))
    return dict(segments=segments,recorded_duration_s=float(duration),
                sampled_flange_and_reference_axes_m=np.sum(arcs,axis=0).tolist(),
                flange_speed_m_s=stats(speed),angular_speed_rad_s=stats(angular),
                flange_increment_mm=stats(1000*speed/RATE),line_point_motion_sensitivity=bounds)


def point_covariance(job):
    frames=load(job/'fusion.json')['frames']
    pos=[]
    rot=[]
    axial=[]
    far=[]
    held=[]
    for frame in frames:
        if not frame['accepted']:
            continue
        cov=np.array(frame['posterior_covariance'])
        pos.append(1000*np.sqrt(np.linalg.eigvalsh(cov[:3,:3])[-1]))
        rot.append(1000*np.sqrt(np.linalg.eigvalsh(cov[3:,3:])[-1]))
        orientation=np.array(frame['estimated_world_T_camera'])[:3,:3]
        for depth,dest in ((1.,axial),(1.875,far)):
            x,y,z=orientation@[0.,0.,depth]
            jac=np.column_stack((np.eye(3),-np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])))
            dest.append(1000*np.sqrt(np.linalg.eigvalsh(jac@cov@jac.T)[-1]))
        held.append(frame['held_p90_mm'])
    return dict(frames=len(pos),camera_position_max_axis_std_mm=stats(pos),
                rotation_max_axis_std_mrad=stats(rot),center_ray_1m_max_axis_std_mm=stats(axial),
                center_ray_1_875m_max_axis_std_mm=stats(far),held_point_to_plane_p90_mm=stats(held))


def sensitivity():
    result=[]
    for v in (.05,.1,.15,.2,.27):
        along=1000*v/RATE
        miss=.5*np.hypot(1.1,along)
        result.append(dict(speed_m_s=v,along_pitch_mm=along,
                           ideal_corner_miss_far_frontal_mm=float(miss),
                           ideal_corner_miss_60deg_mm=float(2*miss),
                           area_30pct_overlap_m2_min=[60*w*v*.7 for w in (.39,1.,2.)]))
    return result


def main():
    m=recorded_trajectory()
    aperture_stats={}
    weights=aperture()
    for d in (EARLIER,JOB):
        f=measure_footprints(d,measured,weights)
        a=np.array([r['projected_aperture_m2'] for r in f['frames']])
        aperture_stats[d.name]=dict(frames=len(a),summed_projected_area_m2=float(a.sum()),
            mean_projected_area_m2=float(a.mean()),unique_20mm_cells=f['unique_20mm_cells'],
            repeated_cell_visits=f['repeated_cell_visits'])
    receipt=dict(scope='measured-only kinematics, estimated uncertainty and catalog sensitivities; no Gocator measurements',
                 source_sha256={str(p):hashlib.sha256(p.read_bytes()).hexdigest()
                                for job in (EARLIER,JOB)
                                for p in (job/'motion.json',job/'fusion.json')},
                 trajectory=m,posterior={d.name:point_covariance(d) for d in (EARLIER,JOB)},
                 recorded_MR130=aperture_stats,sensitivity=sensitivity(),
                 native_profile_rate_hz=RATE,points_per_profile=POINTS,
                 logical_XZ_float32_MB_s=POINTS*RATE*8/1.e6,
                 logical_XYZ_float32_MB_s=POINTS*RATE*12/1.e6)
    print(json.dumps(receipt,indent=2))


if __name__=='__main__':
    main()
