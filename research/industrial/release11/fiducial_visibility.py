"""Geometric candidate-wall screening using public hangar and measured rover paths.

No fiducial is installed, rendered or measured. No object path is accepted.
Nominal marker dimensions and candidate positions are design data, not a survey.
"""
import hashlib
import json
from pathlib import Path

import numpy as np
import trimesh

from rebuild.engine_scene import HANGAR, Rays, model_from_meshes, rig, stl_bytes
from rebuild.mobile_rig import CAMERA
from rebuild.r11_powered_scene import mjcf_parts as powered_parts
from rebuild.scene_layout import stations
from research.industrial import p40_gst


LAYOUT = 'trial-p40-gst-r08'
FX = 960 / np.tan(np.deg2rad(69./2))
FY = 540 / np.tan(np.deg2rad(42./2))
BOARD = .300
CODE = .240
RANGE_PX = 96  # CALITAR published reliability guideline, not a guarantee.


def candidate_patches():
    """Ten fixed wall locations derived from public enclosure dimensions only."""
    result = []
    for x, y, inward in [(-40.,v,(1,0)) for v in (-1.2,-.4,.4,1.2)] + [
            (40.,v,(-1,0)) for v in (-1.2,1.2)] + [
            (v,-36.,(0,1)) for v in (-1.2,1.2)] + [(v,36.,(0,-1)) for v in (-1.2,1.2)]:
        # Front 4 mm inside wall is a geometric flat-placement sensitivity.
        # No attachment method or actual as-built datum is implied.
        n=np.array([*inward,0.])
        u=np.cross([0.,0.,1.],n)
        center=np.array([x,y,.5])
        corners=lambda side: np.array([center + .004*n + a*side/2*u + [0.,0.,b*side/2]
                                       for a,b in ((-1,-1),(1,-1),(1,1),(-1,1))])
        result.append(dict(id=len(result),wall=center.tolist(),normal=n.tolist(),
                           outer=corners(BOARD),code=corners(CODE)))
    return result


def eye(pose):
    x,y,yaw=pose
    c,s=np.cos(yaw),np.sin(yaw)
    cam=np.array([x,y,0.])+np.array([[c,-s,0],[s,c,0],[0,0,1.]])@CAMERA
    return cam,np.array([c,s,0.]),np.array([s,-c,0.]),np.array([0.,0.,-1.])


def project(corners, cam, forward, right, down):
    v=corners-cam
    depth=v@forward
    if np.min(depth)<=0:
        return None
    return np.column_stack((960+FX*(v@right)/depth,540+FY*(v@down)/depth))


def visible(pose,patches,rays=None):
    cam,forward,right,down=eye(pose)
    records=[]
    for p in patches:
        code,outer=p['code'],p['outer']
        if (cam-code.mean(0))@np.array(p['normal'])<=0:
            continue
        uv=project(code,cam,forward,right,down)
        bounds=project(outer,cam,forward,right,down)
        if uv is None or bounds is None or not ((bounds>=0)&(bounds<=[1919,1079])).all():
            continue
        side=float(np.linalg.norm(np.roll(uv,-1,axis=0)-uv,axis=1).min())
        if side < RANGE_PX:
            continue
        # The marker does not exist in the MuJoCo scene. Screen its proposed
        # full area using rays to the 9 points across its physical rectangle.
        clear=None
        if rays is not None:
            probes=np.array([outer[0]+a*(outer[1]-outer[0])+b*(outer[3]-outer[0])
                             for a in (0.,.5,1.) for b in (0.,.5,1.)])
            delta=probes-cam
            dist=np.linalg.norm(delta,axis=1)
            hits=rays.trace(cam,delta/dist[:,None])
            clear=int(np.count_nonzero((hits<0)|(hits>=dist-.0001)))
        records.append(dict(id=p['id'],min_code_side_px=side,clear_probes=clear))
    return records


def route(path,patches):
    m=json.loads(path.read_bytes())
    estimate=m['estimates']
    poses=np.array([r['pose'] for r in estimate])
    times=np.array([r['t'] for r in estimate])
    # Ignore all truth/actual-geometry and score fields. Wrist exposure times
    # are used only to retrieve the estimated base pose, not wrist truth.
    exposure_i=np.clip(np.searchsorted(times,[o['t'] for o in m['observations']],side='right')-1,0,len(times)-1)
    def wall_range(p):
        cam=eye(p)[0]
        return float(min(40.-abs(cam[0]),36.-abs(cam[1])))
    def any_yaw_wall_lower_bound(p):
        return float(min(40.-abs(p[0]),36.-abs(p[1]))-np.hypot(*CAMERA[:2]))
    hits=[visible(p,patches) for p in poses]
    exp=poses[exposure_i]
    return dict(source=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                poses=len(poses),exposures=len(exp),nominal_heading_poses_with_96px_candidate=sum(bool(v) for v in hits),
                nominal_heading_exposures_with_96px_candidate=sum(bool(hits[i]) for i in exposure_i),
                first_exposure_xy_yaw=exp[0].tolist(),wall_range_at_exposures_m=[wall_range(p) for p in exp],
                nearest_wall_lower_bound_any_yaw_m=min(any_yaw_wall_lower_bound(p) for p in exp),
                minimum_ground_fixture_axis_distance_at_exposures_m=float(np.linalg.norm(exp[:,None,:2]-GROUND[None,:,:],axis=2).min()),
                minimum_ground_stair_bbox_distance_at_exposures_m=float(np.linalg.norm(np.maximum(np.maximum([35.65,24.5]-exp[:,:2],exp[:,:2]-[37.15,34.8]),0.),axis=1).min()))


if __name__=='__main__':
    config=stations(LAYOUT)
    GROUND=np.array([s['xyz'][:2] for s in config if s['xyz'][2]<2.])
    raw=stl_bytes(HANGAR)
    hangar=trimesh.load_mesh(HANGAR,process=True)
    tri=hangar.triangles
    vertical=(tri[:,:,2].min(1)<1.)&(tri[:,:,2].max(1)>.2)&(abs(hangar.face_normals[:,2])<.5)
    xy=tri[:,:,:2].mean(1)
    inside=vertical&(np.abs(xy[:,0])<39.9)&(np.abs(xy[:,1])<35.9)
    patches=candidate_patches()
    scene=Rays(model_from_meshes({'hangar':raw}))
    backing=[]
    for p in patches:
        n=np.array(p['normal'])
        # A solid backing at each 300 mm rectangle corner and center, not
        # a statement of wall substrate, anchor capacity, or attachment.
        points=np.vstack((p['outer'],p['outer'].mean(0)))
        hits=[float(scene.trace(q+.396*n,np.array([-n]))[0]) for q in points]
        backing.append(dict(id=p['id'],wall=p['wall'],expected_m=.400,hit_m=hits,
                            verified_geometric_backing=bool(np.allclose(hits,.4,atol=.001))))
    del scene
    fixtures=rig(config,42017)
    poses=[[-36.,0.,np.pi],[-37.,0.,np.pi],[-37.5,0.,np.pi],[-37.,.4,np.pi],[-37.,-.4,np.pi]]
    sight={}
    for name,provider in [('R08 GST',p40_gst.mjcf_parts),('R11 powered GST',powered_parts)]:
        scene=Rays(model_from_meshes({'hangar':raw},provider(fixtures)))
        sight[name]=[dict(candidate_pose=p,geometric_candidates=visible(p,patches,scene)) for p in poses]
        del scene
    paths=[Path('F:/GrayMatter-runs')/run/'motion.json' for run in ('r09-strip-validation-20261218','r09-deficiency-validation-20261218')]
    paths.extend((Path('C:/GrayMatter-runs/r10-augmented-rover-validation/motion/motion.json'),
                  Path('D:/GrayMatter-runs/mjwarp08/combined/motion.json')))
    report=dict(scope='candidate geometry only, no installed or measured markers; actual estimated path replay',
                hangar_sha256=hashlib.sha256(raw).hexdigest(),layout=LAYOUT,
                interior_low_vertical_faces=int(inside.sum()),interior_low_vertical_bounds=[tri[inside].min((0,1)).tolist(),tri[inside].max((0,1)).tolist()],
                patches=backing,launch_geometry=sight,paths=[route(p,patches) for p in paths])
    folder=Path('F:/GrayMatter-runs/mobile-energy/gocator-study')
    with (folder/'fiducial-visibility.json').open('x',encoding='utf8') as f:
        json.dump(report,f,indent=2)
    print(json.dumps(report,indent=2))
