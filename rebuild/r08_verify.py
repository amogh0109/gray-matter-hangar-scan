"""Check motion provenance and every mobile PLY vertex without a reference scene."""
import argparse
from pathlib import Path
import json
import hashlib
import numpy as np

from .r08_capture import IDS,require,digest
from .r08_nav import read
from .r08_fixed import header
from .r08_hardware import validate
from .r08_optical import CONFIG,CAL,slopes,W,H
from .r08_robot import LIMIT
from . import merged_stream
from .r08_pixels import mobile_path,ids_path


def verify(job):
    out=job/'combined'
    report=read(job/'mission-result.json')
    fixed=read(out/'run.json')
    measured=read(out/'fusion.json')
    motion=read(out/'motion.json')
    summary=read(out/'summary.json')
    req=read(job/'drive-request.json')
    cuda_only=req.get('ray_policy')=='cuda-only'
    require(digest(job/'drive-request.json')==report['drive_request_sha256'] and
            digest(out/'summary.json')==report['summary_sha256'],'Summary signature')
    for path,expected in req['job_files'].items():
        require(path in ('pass0/fixed-stage.json','pass1/fixed-stage.json','combined/run.json',
                         'mission.npz','clearance.npz') and digest(job/path)==expected,'Input mismatch')
    require(req['hardware']==validate(IDS) and req['physical_dispatch'] is False,'Inventory')
    require(measured['optics_sha256']==digest(CAL) and measured['config_sha256']==digest(CONFIG),'Camera')
    for name in ('motion.json','fusion.json','run.json','mobile-physics-seating.json'):
        require(summary['files'][name]==digest(out/name),'Digest mismatch '+name)
    require(measured['sha256']=={k:summary['files'][k] for k in ('scan.ply','mobile.ply')},'Measurement hash')
    plans=[r['plan'] for r in motion['replans'] if r.get('result')=='planned']
    if fixed.get('compact'):
        from .r08_compact import take_xyz
        from .r08_compact_bridge import Cloud
        stream=Cloud(out)
        check=take_xyz(out,[p['row'] for p in plans])
        np.testing.assert_array_equal(check,np.asarray([p['aim'] for p in plans]).reshape(-1,3))
    else:
        stream=merged_stream.load(out,out/merged_stream.INDEX)
        with (out/'scan.ply').open('rb') as f:
            head=header(fixed['points'])
            require(f.read(len(head))==head,'Fixed header')
            for item in plans:
                require(0<=item['row']<fixed['points'],'Row')
                f.seek(len(head)+item['row']*12)
                np.testing.assert_array_equal(np.frombuffer(f.read(12),'<f4'),item['aim'])
    trace=motion['trace']
    t=np.array([v['time'] for v in trace])
    stats=motion['stats']
    require(np.all(np.diff(t)>0) and np.max(np.abs(np.array([r['q'] for r in trace]))-LIMIT)<=1e-6
            and stats['steps']==stats['intervals'] and abs(stats['steps']*.005-motion['duration_s'])<1e-6,
            'Incomplete or out-of-bounds motion')
    with np.load(out/'s300.npz') as sweeps:
        sizes=[sum(k.values()) for k in motion['s300_counts']]
        require(all(len(k)==2 for k in motion['s300_counts']) and
                np.array_equal(sizes,sweeps['lengths']) and sum(sizes)==len(sweeps['points']),'S300 rows')
    if cuda_only:
        from .mobile_physics import GRIDS
        expected=sum(len(directions) for _,_,directions,_ in GRIDS)
        require(motion['s300_ray_engine']==req['navigation_backend']=='mujoco_warp.rays'
                and motion['s300_ray_device']==req['ray_device']=='cuda:0'
                and motion['s300_native_rays']==[expected]*len(motion['s300_counts']),
                'Incomplete CUDA navigation ray ledger')
    require(len(motion['observations'])==len(measured['frames']),'Exposure count')
    count=0
    probes=[]
    backend=req.get('backend','mujoco')
    with mobile_path(out,measured).open('rb') as f:
        h=header(measured['mobile_points'])
        require(f.read(len(h))==h,'Mobile header')
        all_rows=hashlib.sha256(h)
        for i,(frame,obs) in enumerate(zip(measured['frames'],motion['observations'])):
            p=out/'mr130'/f'{i:05d}'
            require(frame==read(p.with_suffix('.json')) and frame['backend']==backend and
                    frame['native_pixels']==W*H and frame['settled_s']>=1 and frame['offset']==count
                    and frame['accepted']==obs['accepted'] and frame['points']==obs['points']
                    and frame['accepted']==(frame['points']>0),'Invalid camera ledger')
            if cuda_only:
                require(backend=='mujoco_warp' and frame['ray_engine']=='mujoco_warp.rays'
                        and frame['ray_device']=='cuda:0'
                        and frame['ray_count']==W*H+frame['receiver_in_range']
                        and 'crosscheck' not in frame,'Incomplete CUDA optical ray ledger')
            elif backend=='mujoco_warp':
                c=frame['crosscheck']
                require(frame['ray_engine']=='mujoco_warp.rays' and frame['ray_device'].startswith('cuda:')
                    and c['reference']=='mujoco.mj_multiRay' and 64<=c['batches']<=128 and
                    c['rays']==frame['ray_count']==W*H+frame['receiver_in_range']
                    and 1024<=c['probes']<=c['batches']*16 and c['substitutions']==0
                    and c['common_hits']+c['hit_disagreements']<=c['probes']
                    and 0<=c['over_projector_tolerance']<=c['common_hits'],'GPU ray evidence')
                probes.append(c)
            else:
                require(backend=='mujoco' and frame['ray_engine']=='mujoco.mj_multiRay','CPU ray evidence')
            np.testing.assert_allclose(frame['prior'],obs['estimated_world_T_camera'],atol=1e-10,rtol=0)
            exposure=[r for r in trace if frame['t']-1.+1e-6<r['time']<frame['t']+1.5-1e-6]
            require(len(exposure)>=23 and all(r['mode']=='hold' for r in exposure),'Moving exposure')
            src=p.with_suffix('.z.npy')
            ids=ids_path(out,i,frame)
            require(digest(src)==frame['depth_sha256'] and digest(ids)==frame['pixels_sha256'],'Frame hash')
            image=np.load(src)
            pix=np.load(ids)
            require(image.shape==(H,W) and np.isfinite(image).all() and np.count_nonzero(image)==frame['valid']
                    and len(pix)==frame['points'] and pix.dtype=='<u4' and (pix[1:]>pix[:-1]).all()
                    and (pix<W*H).all(),'Pixels')
            pose=np.array(frame['estimated_world_T_camera'])
            sha=hashlib.sha256()
            for j in range(0,len(pix),150000):
                k=pix[j:j+150000]
                z=image.ravel()[k]
                require((z>0).all(),'Invalid accepted depth')
                xyz=np.column_stack([slopes()[k]*z[:,None],z])@pose[:3,:3].T+pose[:3,3]
                buf=xyz.astype('<f4').tobytes()
                require(buf==f.read(len(buf)),'Mobile reconstruction')
                sha.update(buf)
                all_rows.update(buf)
            require(sha.hexdigest()==frame['xyz_sha256'],'Mobile frame digest')
            count+=len(pix)
        require(not f.read(1) and count==measured['mobile_points'],'Trailing bytes')
        require(all_rows.hexdigest()==summary['files']['mobile.ply'],'Mobile payload hash')
    require(stream.rows==(fixed['points'],count) and sum(stream.rows)==report['merged'],'Export total')
    return dict(fixed=fixed['points'],mobile=count,reconstructed_aims=len(plans),intervals=stats['intervals'],
                motion_events=len(motion['events']),exposures=len(measured['frames']),
                accepted=measured['accepted_frames'],merged_sha256=stream.digest,backend=backend,
                cpu_probes=sum(p['probes'] for p in probes),hit_disagreements=sum(p['hit_disagreements'] for p in probes),
                gpu_only=bool(cuda_only),s300_native_rays=sum(motion.get('s300_native_rays',[])),
                over_projector_tolerance=sum(p['over_projector_tolerance'] for p in probes),
                note='Sealed mobile rows and aim provenance. Full fixed and combined digest replay is separate.')


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('job',type=Path)
    print(json.dumps(verify(parser.parse_args().job),indent=2))
