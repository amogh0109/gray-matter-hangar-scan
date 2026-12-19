"""Official MuJoCo Warp native rectangular P40 measurement experiment."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import time
from types import SimpleNamespace
import numpy as np
import warp as wp
import mujoco_warp as mjw
import mujoco as mj
from . import native,scene_layout,p40_trial
from .r08_capture import save,digest,require,IDS,LAYOUT,SEED
from .r08_strict_capture import guard
from .r08_p40_strict import FixedScene,MapFilter,classify,GROUPS
from .r08_fixed import fit_station,correct_pose,transform
from .r08_compact import load
from .r09_detail_plan import COLS,ROWS,WIDTH
from research.industrial.p40_gst_checks import keep_measured

COARSE_COLS=5028
COARSE_ROWS=round(COARSE_COLS*145/360)
LOW=math.radians(-55)
FLOOR=8<<30


@wp.func
def ray_id(i:int,c0:int,r0:int,height:int,rows:int):
    return wp.int64(c0+i//height)*wp.int64(rows)+wp.int64(r0+i%height)


@wp.kernel
def directions(c0:int,r0:int,height:int,rows:int,step:float,low:float,
               rotation:wp.mat33,seed:int,angular:float,v:wp.array2d(dtype=wp.vec3)):
    i=wp.tid()
    c=c0+i//height
    r=r0+i%height
    state=wp.rand_init(seed,int(wp.uint32(ray_id(i,c0,r0,height,rows))))
    a=float(c)*step
    e=low+(float(r)+.5)*step
    if angular>0.:
        a+=angular*wp.randn(state)
        e+=angular*wp.randn(state)
    v[0,i]=rotation*wp.vec3(wp.cos(a)*wp.cos(e),wp.sin(a)*wp.cos(e),wp.sin(e))


@wp.kernel
def response(c0:int,r0:int,height:int,rows:int,seed:int,near:float,far:float,
             bias:float,s10:float,s25:float,slope:float,drop:float,ppm:float,
             dist:wp.array2d(dtype=float)):
    i=wp.tid()
    r=dist[0,i]
    value=float(-1.)
    if r>=near and r<=far:
        state=wp.rand_init(seed,int(wp.uint32(ray_id(i,c0,r0,height,rows))))
        da=wp.randn(state)
        de=wp.randn(state)
        sigma=s10+wp.clamp((r-10.)/15.,0.,1.)*(s25-s10)+wp.max(0.,r-25.)*slope
        d=r+bias+ppm*r+sigma*wp.randn(state)
        if d>=near and d<=far and wp.randf(state)>=drop:
            value=d
    dist[0,i]=value


def cast(scene,eye,rotation,exclude,window,grid,seed=0,angular=0.,noise=None):
    c0,c1,r0,r1=window
    cols,rows=grid
    if not (0<=c0<c1<=cols and 0<=r0<r1<=rows):
        raise ValueError('Native angular rectangle out of bounds')
    n=(c1-c0)*(r1-r0)
    shape=(1,n)
    if n!=scene.size:
        scene.origins=wp.empty(shape,dtype=wp.vec3)
        scene.exclude=wp.empty(n,dtype=int)
        scene.v=wp.empty(shape,dtype=wp.vec3)
        scene.dist=wp.empty(shape,dtype=float)
        scene.ids=wp.empty(shape,dtype=int)
        scene.normals=wp.empty(shape,dtype=wp.vec3)
        scene.size=n
    scene.origins.fill_(wp.vec3(*eye))
    scene.exclude.fill_(exclude)
    args=[c0,r0,r1-r0,rows]
    wp.launch(directions,dim=n,inputs=args+[math.tau/cols,LOW,
        wp.mat33(*rotation.ravel().tolist()),seed,float(angular),scene.v])
    mjw.rays(scene.m,scene.d,scene.origins,scene.v,GROUPS,True,scene.exclude,scene.dist,
             scene.ids,scene.normals,rc=scene.rc)
    scene.total+=n
    if noise is not None:
        wp.launch(response,dim=n,inputs=args+[seed,*noise,scene.dist])
    return scene.dist


def noise_model(sid,cfg,sequence):
    n=cfg['noise']
    base=np.random.default_rng([SEED,sid,1])
    factor=float(base.standard_normal())
    rng=np.random.default_rng([SEED,sid,1,sequence])
    return (int(rng.integers(1,2**31-1)),math.radians(n['angular_sigma_arcsec']/3600),
        [*cfg['range_m'],factor*n['range_accuracy_m'],n['range_sigma_m_10m'],
         n['range_sigma_m_25m'],n['extra_point_error_m_per_m_beyond_25'],
         n['assumed_dropout_fraction'],factor*n['range_accuracy_ppm']*1e-6])


def sample(scene,setup,cfg,window,grid,sequence):
    sid,eye,R=setup
    seed,angular,noise=noise_model(sid,cfg,sequence)
    exclude=scene.model.body(f'S{sid:02}').id
    return cast(scene,eye,R,exclude,window,grid,seed,angular,noise).numpy().reshape(window[1]-window[0],window[3]-window[2])


def coarse(scene,setup,cfg,folder,az,el):
    sid=setup[0]
    coarse_a=np.arange(COARSE_COLS)*math.tau/COARSE_COLS
    coarse_e=LOW+(np.arange(COARSE_ROWS)+.5)*math.tau/COARSE_COLS
    ranges=np.empty((COARSE_COLS,COARSE_ROWS),'<f4')
    before=scene.total
    for c in range(0,COARSE_COLS,128):
        end=min(c+128,COARSE_COLS)
        ranges[c:end]=sample(scene,setup,cfg,[c,end,0,COARSE_ROWS],(COARSE_COLS,COARSE_ROWS),3)
    require(scene.total-before==COARSE_COLS*COARSE_ROWS,'Incomplete independent coarse scan')
    ranges[ranges<=0]=np.nan
    pose=native.estimate(native.Observation(coarse_a,coarse_e,ranges))
    nav=folder/f'S{sid:02}.npz'
    with nav.open('xb') as out:
        np.savez_compressed(out,origin=pose.origin,rotation=pose.rotation,
            azimuth=coarse_a,elevation=coarse_e,ranges=ranges,full_azimuth=az,full_elevation=el)
    fit=fit_station(nav)
    require(fit['accepted'],'Independent building calibration refused')
    return pose,fit,nav.name


def filter_rectangle(filt,pose,window,block):
    n=block.size
    background=cast(filt.map,pose.origin,pose.rotation,-1,window,(COLS,ROWS))
    heads=wp.array(np.asarray([pose.origin],dtype='f4'),dtype=wp.vec3)
    flags=wp.zeros(n,dtype=wp.uint8)
    ranges=wp.array(block.ravel(),dtype=float)
    wp.launch(classify,dim=n,inputs=[filt.hangar.id,wp.vec3(*pose.origin),heads,
                                    filt.map.v,ranges,background,flags])
    return np.flatnonzero(flags.numpy())


def scan_window(scene,filt,setup,cfg,window,estimate,heads,margin,tables,folder,branch):
    sid=setup[0]
    pose,fit,nav=estimate
    filename=f'{branch}-S{sid:02}.bin'
    c0,c1,r0,r1=window
    n=r1-r0
    valid=count=0
    raw=hashlib.sha256()
    xyz=hashlib.sha256()
    start=scene.total
    before_map=filt.map.total
    tick=time.monotonic()
    with (folder/filename).open('xb') as f:
        for c in range(c0,c1,128):
            end=min(c+128,c1)
            guard(folder,128*n*8+1_000_000)
            rectangle=[c,end,r0,r1]
            block=sample(scene,setup,cfg,rectangle,(COLS,ROWS),2)
            valid+=int(np.count_nonzero(block>0))
            chosen=filter_rectangle(filt,pose,rectangle,block)
            if not len(chosen):
                continue
            rec=np.empty(len(chosen),native.EVIDENCE)
            col,row=np.divmod(chosen,n)
            rec['ray_index']=(c+col)*ROWS+r0+row
            rec['range_m']=block.ravel()[chosen]
            points=native.project(tables,rec['ray_index'],rec['range_m'],pose)
            keep=keep_measured(points,heads,margin)
            rec=rec[keep]
            points=transform(points[keep],fit)
            raw.update(rec)
            xyz.update(points)
            if f.write(rec)!=rec.nbytes:
                raise OSError('Short retained record write')
            count+=len(rec)
    rays=(c1-c0)*n
    require(scene.total-start==rays==filt.map.total-before_map,'Detail ray tally mismatch')
    require(digest(folder/filename)==raw.hexdigest(),'Detail retained hash mismatch')
    return dict(branch=branch,id=sid,window=window,rays=rays,valid=valid,points=count,
        raw=filename,raw_sha256=raw.hexdigest(),xyz_sha256=xyz.hexdigest(),
        evidence=nav,fit=fit,xyz=pose.origin.tolist(),rotation=pose.rotation.tolist(),
        wall_s=time.monotonic()-tick,noise_sequence=2)


def run(source,fixed,plan_path,out):
    from .r08_strict_capture import prepare,identity
    source=source.resolve(strict=True)
    plan=json.loads(plan_path.read_bytes())
    report=load(fixed)
    require(plan['fixed_manifest_sha256']==digest(fixed/'run.json'),'Changed measured plan baseline')
    require(plan['native_grid']==[COLS,ROWS] and plan['window_width']==WIDTH and
            1<=len(plan['pairs'])<=6,'Unexpected experimental shape')
    original=json.loads((fixed.parent/'pass0/request.json').read_bytes())
    require(original['upload_sha256']==digest(source),'Changed upload')
    sids=[p['target']['sid'] for p in plan['pairs']]
    require(len(set(sids))==len(sids),'Repeated scanner')
    for pair in plan['pairs']:
        require(pair['target']['sid']==pair['control']['sid'],'Unmatched scanner')
        for branch in ('target','control'):
            a=pair[branch]
            c0,c1,r0,r1=a['window']
            require(c1-c0==r1-r0==WIDTH and 0<=c0<c1<=COLS and 0<=r0<r1<=ROWS,'Invalid plan rectangle')
            np.testing.assert_array_equal(compact_anchor(fixed,a['row']),np.array(a['anchor'],dtype='<f4'))
    out=out.resolve()
    require(out.drive.upper()=='C:' and out.parent.name=='GrayMatter-runs' and not out.exists(),'Use authorized fresh C project directory')
    guard(out.parent,800_000_000)
    out.mkdir()
    save(out/'plan.json',plan)
    started=time.monotonic()
    cfg,(az,el),meta,request,layout,model,seating=prepare(source)
    require(seating['verified'] and not seating['collisions'],'Fixture clearance')
    save(out/'physics-seating.json',seating)
    wp.config.kernel_cache_dir=os.environ['WARP_CACHE_PATH']
    wp.init()
    scene=FixedScene(model)
    filt=MapFilter(native.model_from_meshes({'hangar':native.stl_bytes(native.HANGAR)}),az,el)
    setup={s[0]:s for s in layout}
    # Compare a bounded native block to real MuJoCo CPU rays before acquisition.
    first=plan['pairs'][0]['target']
    _,eye,R=setup[first['sid']]
    c0,c1,r0,r1=first['window']
    block=[c0,c0+32,r0,r0+32]
    exclude=model.body(f"S{first['sid']:02}").id
    gpu=cast(scene,eye,R,exclude,block,(COLS,ROWS)).numpy().ravel()
    from .engine_scene import Rays
    cpu=Rays(model).trace(eye,scene.v.numpy().reshape(-1,3),exclude)
    both=(gpu>0)&(cpu>0)
    discrepancy=np.abs(gpu[both]-cpu[both])
    validation=dict(rays=len(gpu),hit_status_disagreements=int(np.sum((gpu>0)!=(cpu>0))),
                    common_hit_count=int(both.sum()),common_median_mm=float(np.median(discrepancy)*1000),
                    common_p99_mm=float(np.quantile(discrepancy,.99)*1000),reference='mujoco.mj_multiRay')
    save(out/'ray-validation.json',validation)
    require(validation['hit_status_disagreements']<=2 and validation['common_p99_mm']<.2,
            'CPU and GPU bounded comparison failed')
    estimates={}
    for sid in sids:
        guard(out,50_000_000)
        estimates[sid]=coarse(scene,setup[sid],cfg,out,az,el)
        print('Independent coarse survey',sid,flush=True)
    eyes=np.array([s['xyz'] for s in report['stations']])
    for i,s in enumerate(report['stations']):
        if s['id'] in estimates:
            eyes[i]=estimates[s['id']][0].origin
    margin=max(report['acquisition']['fixture_margin_m'],.005+3*max(e[0].rms_m for e in estimates.values()))
    tables=np.cos(az),np.sin(az),np.cos(el),np.sin(el)
    results=[]
    for branch in ('control','target'):
        for pair in plan['pairs']:
            choice=pair[branch]
            sid=choice['sid']
            row=scan_window(scene,filt,setup[sid],cfg,choice['window'],estimates[sid],eyes,margin,tables,out,branch)
            results.append(row)
            save(out/f'{branch}-S{sid:02}.json',row)
            print(branch,sid,row['rays'],row['points'],round(row['wall_s'],2),flush=True)
    require(digest(source)==original['upload_sha256'] and request['source_hashes']==identity(),'Changed scene or fixed sources')
    hashes={p.name:digest(p) for p in out.iterdir() if p.is_file()}
    result=dict(engine='mujoco_warp.rays',grid=[COLS,ROWS],coarse_grid=[COARSE_COLS,COARSE_ROWS],
                coarse_rays=len(sids)*COARSE_COLS*COARSE_ROWS,points=results,layout=LAYOUT,
                plan_sha256=digest(plan_path),source_sha256=digest(source),measured_fixture_margin_m=margin,
                baseline_sha256=digest(fixed/'run.json'),build_hashes=request['source_hashes'],
                module_sha256=digest(Path(__file__)),sha256=hashes,wall_s=time.monotonic()-started,
                physical_detail_per_window_s_lower=3246*WIDTH**2/(COLS*ROWS),
                physical_coarse_s_estimate=58,physical_schedule='Separate fully charged engineering trial. Same optical phase and installed positions; no physical firmware validation.')
    save(out/'result.json',result)
    return result


def compact_anchor(fixed,row):
    from .r08_compact import take_xyz
    return take_xyz(fixed,[row])[0]


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('source',type=Path)
    p.add_argument('fixed',type=Path)
    p.add_argument('plan',type=Path)
    p.add_argument('out',type=Path)
    args=p.parse_args()
    run(args.source,args.fixed,args.plan,args.out)
