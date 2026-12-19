"""Read-only MR130 aperture, reach and measured view-opportunity diagnostics."""
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from rebuild.r08_fixed import header
from rebuild.r08_mount import attach, TOOL_T_OPTICAL
from rebuild.r08_optical import CFG, slopes, H, W
from rebuild.r08_plan import AXLE, HALF, LAUNCH, STEP, route
from rebuild.r08_robot import DECK_Z, LIMIT, REACH, Robot, STOW
from rebuild.r08_sensor import recover
from rebuild.r08_pixels import measured as measured_r08
from rebuild.r09_plan import keys, PatchMission
from rebuild.r09_robot_pass import initial_paths
from rebuild.r09_store import measured as measured_r09
from rebuild.r09_view_gain import SurfaceOpportunity, cross_station_offsets


def aperture():
    s=slopes().reshape(H,W,2)
    area=np.empty((H,W),np.float32)
    for a in range(0,H,128):
        b=min(H,a+128)
        lo,hi=max(a-1,0),min(b+1,H)
        dv,du=np.gradient(s[lo:hi],axis=(0,1))
        area[a:b]=np.abs(du[:,:,0]*dv[:,:,1]-du[:,:,1]*dv[:,:,0])[a-lo:b-lo]
    return area.ravel()


def measure_footprints(job,reader,weights):
    union=set()
    frames=[]
    fusion=json.loads((job/'fusion.json').read_bytes())
    for i,record in enumerate(fusion['frames']):
        if not record['accepted']:
            continue
        z,ids=reader(job,i,record)
        depth=z.ravel()[ids]
        area=float(np.sum(weights[ids]*depth**2,dtype=np.float64))
        cells=set()
        for j in range(0,len(ids),150000):
            xyz=recover(ids[j:j+150000],z,np.array(record['estimated_world_T_camera']))
            cells.update(map(int,np.unique(keys(xyz,.02))))
        new=len(cells-union)
        union.update(cells)
        frames.append(dict(frame=i,projected_aperture_m2=area,cells=len(cells),
                           new_cells=new,median_depth_m=float(np.median(depth))))
    return dict(frames=frames,unique_20mm_cells=len(union),
                repeated_cell_visits=sum(f['cells'] for f in frames)-len(union))


def main():
    fixed=Path('D:/GrayMatter-runs/mjwarp08')
    prepared=Path('F:/GrayMatter-runs/solution-lab-r09-prepared')
    validation=Path('F:/GrayMatter-runs/r09-strip-validation-20261218')
    receipt=json.loads((prepared/'preparation.json').read_bytes())
    run=json.loads((fixed/'combined/run.json').read_bytes())
    spans=[s for group in run['passes'] for s in group['stations'] if s['points']]
    with np.load(fixed/'mission.npz') as f:
        coarse=dict(f)
    with np.load(prepared/'mission.npz') as f:
        index=dict(f)
    n=receipt['sample_count']
    source=Path('F:/GrayMatter-runs/solution-lab-r08/gpu-single-20261218/scan.ply')
    with source.open('rb') as f:
        assert f.read(len(header(n)))==header(n)
    sample=np.memmap(source,'<f4','r',offset=len(header(n)),shape=(n,3))
    weights=aperture()
    print('calibrated projected plane area at 1.3 m',float(weights.sum()*1.3**2))
    print('R08',json.dumps(measure_footprints(fixed/'combined',measured_r08,weights)))
    print('R09',json.dumps(measure_footprints(validation,measured_r09,weights)))
    sets={h:set() for h in (.2,.4)}
    for start in range(0,len(sample),300000):
        for h,cells in sets.items():
            cells.update(map(int,np.unique(keys(sample[start:start+300000],h))))
    print('Grid proxies',[(h,len(s),len(s)*h*h) for h,s in sets.items()])
    mission=PatchMission(index)
    paths=route(mission.safe(),LAUNCH)
    safe_tree=cKDTree(np.argwhere(np.isfinite(paths[1]))*STEP-HALF)
    eye_bound=REACH+np.linalg.norm(TOOL_T_OPTICAL[:3,3])
    rootz=AXLE+DECK_Z
    far_corner=np.sqrt(1+np.square(np.tan(np.deg2rad(np.array(CFG['fov_deg']))/2)).sum())
    for name,data in (('coarse',coarse),('fine',index)):
        a=data['xyz']
        d=np.hypot(safe_tree.query(a[:,:2])[0],a[:,2]-rootz)
        print(name,len(a),float(a[:,2].min()),float(a[:,2].max()),
              'possible necessary reach',int(np.count_nonzero(d<=eye_bound+far_corner*CFG['range_m'][1])))
    robot=Robot(tool=attach,tool_T_optical=TOOL_T_OPTICAL)
    eyes=[]
    for q in np.random.default_rng(19).uniform(-LIMIT,LIMIT,(1200,6)):
        if robot._eligible(q):
            eyes.append(robot.fk(q,[0,0,0],optical=True)[:3,3])
    print('isolated eligible poses',len(eyes),'optical height',float(np.min(np.array(eyes)[:,2])),
          float(np.max(np.array(eyes)[:,2])),'analytical upper bound',rootz+eye_bound)
    offsets,valid=cross_station_offsets(index,sample,spans,receipt['stride'])
    gain=SurfaceOpportunity(index,offsets,valid)
    print('comparable patches',int(valid.sum()),'offset quantiles mm',np.quantile(offsets[valid],[.5,.9,.99])*1000)
    print('weak density',int(np.count_nonzero(gain.density>.25)),
          'disagreement',int(np.count_nonzero(gain.discrepancy>.25)))
    frames=json.loads((validation/'fusion.json').read_bytes())['frames']
    print('R09 projected opportunity',[gain.evaluate(x['estimated_world_T_camera']) for x in frames])
    raw=gain.target_priority()
    reranked=PatchMission(dict(index,priority=raw+.02*index['priority']))
    choice=reranked.choose(np.r_[LAUNCH,0.])
    pose=np.r_[choice['xy'],choice['yaw']]
    path=next(initial_paths(reranked,robot,choice,pose,STOW),None)
    print('reranked plan',choice['row'],choice['travel_m'],
          None if path is None else gain.evaluate(robot.fk(path['samples'][-1]['q'],pose,optical=True)))


if __name__=='__main__':
    main()
