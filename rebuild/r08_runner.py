"""One Release 08 entry point, from an unmodified upload or a sealed fixed stage."""
from pathlib import Path
import argparse
import shutil
import time
from . import r08_capture as fixed, r08_nav as nav
from .r08_hardware import validate,inventory
from .r08_capture import digest, require, save

HERE=Path(__file__).parent
GiB=1<<30


def admission(parent):
    # Additional stage-specific checks remain mandatory for this unknown object.
    check=fixed.prepare(parent,0)
    require(shutil.disk_usage(parent).free>=check['required_bytes']+16*GiB,
            'Need space for a retained pass before next native admission')
    return check


def mobile(source,job,progress=print,*,backend='mujoco_warp',reference=None):
    from .r08_strict_mission import require_cuda
    require(backend=='mujoco_warp','R08 acquisition requires CUDA')
    require_cuda()
    from .r08_drive import execute
    import numpy as np
    from .r08_mount import TOOL_T_OPTICAL
    from .r08_robot import LIMIT
    out=job/'combined'
    require(not (out/'motion.json').exists(),'Never replace a recorded trial')
    np.testing.assert_allclose(TOOL_T_OPTICAL[:3,:3],np.eye(3))
    np.testing.assert_allclose(TOOL_T_OPTICAL[:3,3],[-.056,-.0945,.0405])
    require(LIMIT[-1]<=np.deg2rad(89.),'Unqualified wrist roll')
    proof=validate(fixed.IDS)
    cfg=inventory()['power']
    req=nav.read(job/'pass1/request.json')
    run=nav.read(out/'run.json')
    compact=bool(run.get('compact',False))
    require(compact,'R08 requires official fixed measurements')
    if compact:
        require(run['engine']=='mujoco_warp.rays' and all(
            nav.read(job/f'pass{i}/request.json')['engine']==run['engine'] for i in range(2)),
            'Fixed backend must use official MuJoCo Warp')
    require(run['duration_s']==req['acquisition_window_s'] and
            run['duration_s']+240<=cfg['catalogue_max_runtime_s'],'Powered window')
    components='runner capture fixed calibration nav plan drive hardware robot motion guard mount optical sensor registration'
    if compact:
        components+=' compact compact_bridge strict_capture p40_strict strict_mission pixels'
    if backend=='mujoco_warp':
        components+=' wrist_mjwarp'
    paths=[HERE/f'r08_{name}.py' for name in components.split()]
    paths.extend(HERE/name for name in ('r08_inventory.json','r08_mr130.json','r08_mr130_optics.json',
                  'mobile_physics.py','mobile_rig.py','mobile_clearance.py','merged_stream.py'))
    inputs={p.name:digest(p) for p in paths}
    record=dict(hardware=proof,inputs=inputs,physical_dispatch=False,backend=backend,
                ray_policy='cuda-only',navigation_backend='mujoco_warp.rays',ray_device='cuda:0',job_files={
        k:digest(job/k) for k in ('pass0/fixed-stage.json','pass1/fixed-stage.json',
                                  'combined/run.json','mission.npz','clearance.npz')})
    save(job/'drive-request.json',record)
    start=time.monotonic()
    progress('Measured map ready. Loading the mounted MR130 and drive guard')
    budget=cfg['catalogue_max_runtime_s']-run['duration_s']
    result=execute(source,job,progress,backend=backend,reference=reference,
                   **(dict(limit_s=budget,view_limit=None) if compact else {}))
    elapsed=time.monotonic()-start
    prog=result['duration_s']
    fused=nav.read(out/'fusion.json')
    wrist=result['stats']['wrist']
    power=dict(camera_idle_wh_estimate=cfg['camera_idle_w']*(600+prog)/3600,
          arm_typical_program_wh_estimate=cfg['arm_typical_program_w']*prog/3600,
          catalogue_rover_ceiling_s=cfg['catalogue_max_runtime_s'],
          scanner_pair_per_head_wh=run['acquisition']['batteries']['capacity_wh'],
          two_sweeps_per_head_peak_bound_wh=req['peak_acquisition_bound_wh_per_head'],
          model='Scanner bound only during acquisition. Camera idle and typical arm sensitivities exclude drive, wake and warmup transients.',
          status='HOLD_UNVERIFIED',charge_credit_wh=0,loaded_runtime_s=cfg['loaded_runtime_s'],
          charge_s=cfg['charge_s'],actuation_authorized=False)
    report=dict(status=result['status'],fixed_s=run['duration_s'],motion_s=prog,
        scope='Engineering simulation. P40, S300 and MR130 sensor rays use official MuJoCo Warp CUDA. MuJoCo motion and safety checks run on the host.',
        modeled_acquisition_and_drive_s=run['duration_s']+prog,
        time_to_full_coverage_s=None,motion_and_fusion_wall_s=elapsed,
        notes='Concurrent fixed heads, two sequential exposures. Assumes camera warm-up overlaps fixed stage. Excludes planning latency and commissioning.',
        power=power,drive_request_sha256=digest(job/'drive-request.json'),
        summary_sha256=digest(out/'summary.json'),statistics=result['stats'],
        confirmed_contacts=[e for e in result['events'] if e['confirmed']],
        unresolved_motion=[e for e in result['events'] if not e['confirmed']],
        verified_wrist_clearance_m=wrist['min_clearance_m'],
        fixed=wanted(run,fused),mobile=fused['mobile_points'],merged=fused['merged_points'],
        exposures=len(fused['frames']),accepted=fused['accepted_frames'],
        replans=sum(e['result']=='planned' for e in result['replans'] if 'result' in e),
        changed_during_execution=[p for p,h in inputs.items() if digest(HERE/p)!=h])
    save(job/'mission-result.json',report)
    progress(f"{result['status']}, {report['accepted']}/{report['exposures']} accepted, {report['merged']:,} XYZ")
    return report


def wanted(run,fusion):
    require(run['points']==fusion['fixed_points'] and
            fusion['fixed_points']+fusion['mobile_points']==fusion['merged_points'],'Fusion row count')
    return run['points']


def historical_diagnostic(source,job,progress=print):
    raise RuntimeError('CPU diagnostic execution disabled by operator')


def run(source,job,progress=print):
    """Desktop and web use the same native strict acquisition child."""
    from .r08_strict_mission import launch
    return launch(Path(source),Path(job),progress)


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('source',type=Path)
    cli.add_argument('job',type=Path)
    cli.add_argument('--sealed-fixed',action='store_true',help='Append a first mobile trial after calibrated fixed stage and navigation')
    args=cli.parse_args()
    (mobile if args.sealed_fixed else run)(args.source,args.job,lambda text:print(text,flush=True))
