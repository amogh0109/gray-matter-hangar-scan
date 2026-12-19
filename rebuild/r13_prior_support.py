"""Hash-bound prior measured wrist support for a fresh successor rover."""
import hashlib
import json
from pathlib import Path

import numpy as np

from .r08_capture import digest,require
from .r09_plan import PatchMission
from .r09_store import Mobile,frame_bytes


def read(path):return json.loads(Path(path).read_bytes())


def verify_sources(fixed_job,continuations):
    fixed_job=Path(fixed_job).resolve()
    jobs=[fixed_job,*[Path(p).resolve() for p in continuations]]
    require(len(set(jobs))==len(jobs),'Duplicate prior native source')
    fixed_sha=digest(fixed_job/'fixed/run.json');fixed=read(fixed_job/'fixed/run.json')
    sources=[]
    for i,job in enumerate(jobs):
        fusion=read(job/'motion/fusion.json');result=read(job/'motion/mission-result.json')
        request=read(job/'motion/request.json')
        actual_fusion=digest(job/'motion/fusion.json');actual_motion=digest(job/'motion/motion.json')
        require(digest(job/'fixed/run.json')==fixed_sha==request['fixed_sha256'] and
                fusion['fixed_points']==result['fixed']==fixed['points'] and
                result['exposures']==len(fusion['frames']) and result['accepted']==fusion['accepted_frames'] and
                result['mobile']==fusion['mobile_points'],'Changed prior measured fixed or wrist data')
        if i==0:
            stop=read(job/'operator-stop.json');summary=read(job/'summary.json')
            require(stop['worker_stopped'] and actual_motion==stop['motion_sha256']==summary['motion_sha256'] and
                    actual_fusion==stop['fusion_sha256']==summary['fusion_sha256'],'Changed original stopped source')
        else:
            continuation=read(job/'continuation-manifest.json')
            require(actual_fusion==continuation['new_fusion_sha256'] and
                    fusion['sha256']['mobile.ply']==continuation['new_mobile_sha256'] and
                    continuation['fixed_manifest_sha256']==fixed_sha and
                    result['status']!='exception','Unsealed continuation source')
        sources.append(dict(job=str(job),fusion_sha256=actual_fusion,motion_sha256=actual_motion,
                            mobile_sha256=fusion['sha256']['mobile.ply'],points=fusion['mobile_points'],
                            accepted=fusion['accepted_frames'],exposures=len(fusion['frames']),duration_s=result['duration_s']))
    return sources


def measured_metadata(path):
    estimates=[];observations={};selected=None;buf=[]
    with path.open(encoding='utf8') as file:
        for line in file:
            if line.startswith('  "'):
                key=line.split('"',2)[1]
                selected=key if key in ('estimates','observations') else None
                buf=[]
                if estimates and observations and selected is None:break
                continue
            if selected is None:continue
            if line.startswith('    {') and not line.startswith('     '):buf=[line]
            elif buf:
                buf.append(line)
                if line.startswith('    }') and not line.startswith('     '):
                    row=json.loads(''.join(buf).rstrip().rstrip(','));buf=[]
                    if selected=='estimates':estimates.append((row['t'],row['pose']))
                    else:observations[round(row['t'],6)]=row
    require(estimates and observations,'Missing measured observation lineage')
    return np.array([e[0] for e in estimates]),np.array([e[1] for e in estimates]),observations


def seed(mission,sources,progress=print):
    """Only accepted, native reprojected XYZ enters surface/obstacle memory."""
    row_index={int(row):i for i,row in enumerate(mission.rows)}
    total=accepted=closed=0
    for source in sources:
        job=Path(source['job']);motion=job/'motion'
        require(digest(motion/'motion.json')==source['motion_sha256'] and digest(motion/'fusion.json')==source['fusion_sha256'],
                'Prior sealed evidence changed before seed')
        fusion=read(motion/'fusion.json');times,poses,observations=measured_metadata(motion/'motion.json')
        logical=Mobile(motion,fusion['frames'],fusion['mobile_points']);h=hashlib.sha256(logical.header)
        points=count=0
        for i,frame in enumerate(fusion['frames']):
            if not frame['accepted']:
                require(frame['points']==0,'Rejected prior points cannot seed support');continue
            witness=observations[round(frame['t'],6)];row=int(witness['row'])
            j=int(np.argmin(abs(times-frame['t'])))
            require(witness['accepted'] and witness['points']==frame['points'] and abs(times[j]-frame['t'])<1e-5 and row in row_index,
                    'Previous accepted wrist observation lineage changed')
            payload=frame_bytes(motion,i,frame);h.update(payload)
            xyz=np.frombuffer(payload,'<f4').reshape(-1,3)
            choice=dict(row=row,yaw=float(poses[j,2]),aim=mission.index['xyz'][row_index[row]].tolist())
            closed+=PatchMission.feedback(mission,choice,frame,xyz)
            points+=len(xyz);count+=1
            progress(f'Historical accepted support: {job.name} {count}/{source["accepted"]}, {points:,} measured points')
        require(count==source['accepted'] and points==source['points'] and h.hexdigest()==source['mobile_sha256'],
                'Changed prior logical mobile stream')
        total+=points;accepted+=count
    mission.retries.clear();mission.last=None;mission.direction=None;mission.log.clear()
    result=dict(sources=sources,accepted_frames=accepted,measured_points=total,
                confirmed_fixed_witness_patches=closed,measured_wrist_voxels=len(mission.wrist_cells),
                current_raw_pose_unchanged_by_seed=True,old_anchors_reused=False,
                scope='Historical measured surface and obstacle support only; no old control state or reference score')
    mission.log.append(dict(reason='Verified prior measured wrist support',result='prior support',**result))
    return result
