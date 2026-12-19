"""Separate bounded powered P40 engineering smoke, explicitly invoked on a GPU lease."""
import argparse
import ctypes
from pathlib import Path
import shutil
import time
import numpy as np

from .r08_capture import digest,save,require,IDS
from .r10_runner import FLOOR
from .r11_runner import PoweredScene,ROOT


def preflight(out):
    require(out.parent==Path('F:/GrayMatter-runs') and not out.exists(),
            'Use a new dedicated F:/GrayMatter-runs smoke folder')
    require(shutil.disk_usage(out.parent).free>=FLOOR+150_000_000,'Powered smoke would breach storage reserve')


def available_ram():
    fields=[('length',ctypes.c_uint32),('load',ctypes.c_uint32)]+[(k,ctypes.c_uint64) for k in
        ('total','available','total_page','available_page','total_virtual','available_virtual','extended')]
    class Memory(ctypes.Structure):_fields_=fields
    status=Memory();status.length=ctypes.sizeof(status)
    if not ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(status)):
        raise OSError('Unable to check host memory')
    return status.available


def run(source,out,sid,variant='original'):
    from .r08_strict_mission import require_cuda
    from .r10_detail import stage_calibration
    from .r08_p40_strict import FixedScene,MapFilter
    from .r08_fixed import correct_pose,transform
    from .r09_detail_capture import COARSE_COLS,COARSE_ROWS
    from .r09_detail_plan import window,WIDTH
    from . import native,scene_layout
    preflight(out)
    require(available_ram()>=1<<30,'Insufficient available physical memory for bounded powered validation')
    adapter=PoweredScene.load(variant)
    identity=adapter.identity()
    device=require_cuda()
    t=time.monotonic()
    cfg,(az,el),meta,request,rig,model,audit=adapter.prepare(source)
    require(identity==request['source_hashes'],'Changed powered smoke scene')
    setup=next(item for item in rig if item[0]==sid)
    # The unmeasured heads contribute only nominal installation map coordinates
    # during this one-head diagnostic. Full acquisition supplies measured poses.
    stations=adapter.placements
    require([s['id'] for s in stations]==list(IDS),'Unexpected fixture design')
    eyes=np.array([s['xyz'] for s in stations]);rotations=np.repeat(np.eye(3)[None],len(IDS),axis=0)
    out.mkdir()
    save(out/'physics-seating.json',audit)
    scene=FixedScene(model)
    power_ids=np.array([g for g in range(model.ngeom) if model.geom(g).name.startswith('PWR_')])
    require(len(power_ids)>0,'Powered geometry absent from native scene')
    witnesses={}
    phase='coarse'
    def witness(physics):
        # Geometry labels are stored only as physics audit counts. No hit labels
        # are used to choose the target or to filter the submitted point stream.
        count=int(np.isin(physics.ids.numpy(),power_ids).sum())
        witnesses[phase]=witnesses.get(phase,0)+count
        require(available_ram()>=512<<20 and time.monotonic()-t<180.,
                'Bounded smoke stopped at resource/time limit')
    estimate=stage_calibration(scene,setup,cfg,out,az,el,1000,physics_witness=witness)
    pose,fit,nav=estimate
    slot=list(IDS).index(sid)
    eyes[slot]=pose.origin;rotations[slot]=pose.rotation
    margin=max(.02,.005+3*pose.rms_m)
    with np.load(out/nav,allow_pickle=False) as coarse:
        ca,ce,ranges=coarse['azimuth'],coarse['elevation'],coarse['ranges']
    table=np.cos(ca),np.sin(ca),np.cos(ce),np.sin(ce)
    building=native.model_from_meshes({'hangar':native.stl_bytes(native.HANGAR)})
    filter_coarse=MapFilter(building,ca,ce)
    measured=[];indices=[]
    for i in range(0,COARSE_COLS,128):
        block=ranges[i:i+128];offset=i*COARSE_ROWS
        chosen=filter_coarse.select(pose,offset,block)
        if not len(chosen):continue
        ids=offset+chosen
        points=native.project(table,ids,block.ravel()[chosen],pose)
        retain=adapter.keep_measured(points,eyes,margin,rotations)
        measured.append(transform(points[retain],fit));indices.append(ids[retain])
    require(measured,'Coarse measurement yielded no supported foreground')
    points=np.concatenate(measured);ids=np.concatenate(indices)
    del measured,indices,ranges,filter_coarse
    require(len(points)>0,'No measured foreground survived known-equipment rejection')
    # Choose the densest coarse angular cell with a usable native rectangle
    # around one measured foreground point; no reference or simulator labels.
    c,r=np.divmod(ids,COARSE_ROWS)
    grid_width=max(1,round(WIDTH*COARSE_COLS/len(az)))
    key=(c//grid_width)*(COARSE_ROWS//grid_width+1)+r//grid_width
    populated,counts=np.unique(key,return_counts=True)
    station_eye,station_rotation=correct_pose(pose.origin,pose.rotation,fit)
    station=dict(xyz=station_eye,rotation=station_rotation)
    selected=None
    for k in populated[np.argsort(-counts,kind='stable')]:
        use=np.flatnonzero(key==k)
        center=points[use].mean(axis=0)
        pick=use[np.argmin(np.linalg.norm(points[use]-center,axis=1))]
        rectangle=window(points[pick],station)
        if rectangle is not None:
            selected=(pick,rectangle);break
    require(selected is not None,'No supported native smoke rectangle')
    pick,rectangle=selected
    save(out/'measured-plan.json',dict(sid=sid,raw_coarse_ray=int(ids[pick]),anchor=points[pick].tolist(),
        window=rectangle,coarse_foreground_rows=len(points),frozen=True,nav_sha256=digest(out/nav),
        fixture_pose_basis='One measured head; other 14 installation positions nominal for this diagnostic'))
    phase='detail'
    require(shutil.disk_usage(out).free>=FLOOR+50_000_000,'No capacity for native detail rectangle')
    filt=MapFilter(building,az,el)
    tables=np.cos(az),np.sin(az),np.cos(el),np.sin(el)
    result=adapter.scan_window(scene,filt,setup,cfg,rectangle,estimate,eyes,margin,tables,out,'target',
        estimated_rotations=rotations,physics_witness=witness)
    require(result['rays']==WIDTH**2 and result['points']>0,'Incomplete or empty native detail capture')
    require(adapter.identity()==identity and digest(source)==request['upload_sha256'],'Powered smoke source changed')
    receipt=dict(scope='One powered head, coarse registration and one full native detail tile; engineering smoke only',
        scene_source_hashes=identity,upload_sha256=request['upload_sha256'],physical_dispatch=False,
        ray_engine='mujoco_warp.rays',device=str(device),head=sid,coarse_rays=COARSE_COLS*COARSE_ROWS,
        detail=result,physics_only_power_first_hits=witnesses,wall_s=time.monotonic()-t,
        measurement_plan_sha256=digest(out/'measured-plan.json'),physics_seating_sha256=digest(out/'physics-seating.json'))
    save(out/'receipt.json',receipt)
    print('Powered smoke sealed:',out,'accepted native detail rows',result['points'])


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--source',type=Path,default=ROOT/'public/models/b787_10.stl')
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--head',type=int,choices=IDS,default=1)
    ap.add_argument('--layout',choices=('original','s04'),default='original')
    ap.add_argument('--execute',action='store_true',help='Only when an exclusive short GPU validation lease is authorized')
    a=ap.parse_args();out=a.out.resolve()
    if a.execute:run(a.source.resolve(strict=True),out,a.head,a.layout)
    else:
        preflight(out)
        print('Bounded one-head storage check passed; no GPU or model execution.')
