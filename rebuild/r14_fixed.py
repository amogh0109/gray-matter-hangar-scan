"""Fresh powered R14 acquisition; same native scanner and energy ledger, new ranking."""
import hashlib
import time
from pathlib import Path
import shutil

import numpy as np

from .r08_capture import digest, require, save
from .r10_evidence import baseline, detail_stage
from .r10_runner import fresh_admission, require_cuda
from .r10_native_capture import Allocator, available_paths, FLOOR, PRIMARY_SPARE, sweep
from .r10_detail import capture, COARSE_SECONDS, DETAIL_SECONDS
from .r10_incremental import sample_reference
from .r10_power import begin, window_allowance, powered_idle
from .r11_adaptive import allocation, measured_patches
from .r10_dense_detail_plan import prefilter
from .r14_native_gain import plan


def planner_index(manifest, sample, rows, stride):
    """Construct measured coarse candidates without repeating the full logical PLY hash."""
    cells,sources=measured_patches(manifest,sample,rows)
    models={station['id']:station for station in manifest['stations']}
    picks,unresolved=prefilter(cells,sources,models)
    require(picks,'No stable measured fixed patches available')
    mapping=dict(xyz=np.asarray([p['anchor'] for p in picks],'<f4'),
                 rows=np.asarray([p['row'] for p in picks],np.int64),
                 sources=np.asarray([sum(1<<(sid-1) for sid in sources[p['key']]) for p in picks],np.uint32),
                 normals=np.asarray([p['normal'] for p in picks],'<f4'),
                 spacing_m=np.asarray([.20/np.sqrt(max(1,p['coarse_measured_rows']*stride)) for p in picks]),
                 views=np.asarray([p['observed_sources'] for p in picks]))
    return mapping,unresolved


def suppress_repeat_centers(selection,manifest):
    """Permit partly overlapping fences only when their measured aim is new."""
    prior={}
    for span in manifest['spans']:
        if span['kind']=='window':
            prior.setdefault(span['id'],[]).append(span['window'])
    selected=[];skipped=[]
    for window in selection['windows']:
        c0,c1,r0,r1=window['window']
        c=(c0+c1)/2.;r=(r0+r1)/2.
        repeated=any(a<=c<b and x<=r<y for a,b,x,y in prior.get(window['sid'],[]))
        if repeated:
            skipped.append(dict(sid=window['sid'],row=window['row'],window=window['window']))
        else:
            selected.append(window)
    covered={row for w in selected for row in w['distinct_deficient_anchors']}
    return dict(selection,windows=selected,unique_deficient_anchors=len(covered),
                repeat_center_suppressed=skipped,
                original_proposed_count=len(selection['windows']))


def fresh(source,job,progress,adapter,power,surveys=2,allocation_windows=4):
    """Acquire full native surveys, then measured-only, energy-bounded detail stages."""
    from .r08_strict_capture import FixedScene, MapFilter
    from . import native
    require(power['configured'] and power['mode']=='r11-powered','Qualified powered scene required')
    require(window_allowance(begin(surveys,power),1,COARSE_SECONDS,DETAIL_SECONDS)>0,
            'No adaptive scanner energy available')
    fresh_admission(job,allocation_windows,surveys,power,adapter.storage)
    require_cuda()
    roots=available_paths(job,adapter.storage)
    job.mkdir()
    save(job/'run-request.json',dict(release='R14',source=str(source),upload_sha256=digest(source),
         layout_variant=adapter.variant,physical_layout_sha256=adapter.layout_sha256,surveys=surveys,
         allocation_windows=allocation_windows,logical_windows=adapter.logical_windows,
         anchors=adapter.anchor_count,energy=power,storage=adapter.storage,source_hashes=adapter.identity(),
         planner_sha256=digest(Path(__file__).with_name('r14_native_gain.py')),
         physical_dispatch=False,started_epoch_s=time.time()))
    allocator=Allocator(job,roots,adapter.storage)
    prepared=adapter.prepare(source)
    cfg,(az,el),meta,request,layout,model,seats=prepared
    require(seats['verified'] and not seats['collisions'],'Initial fixture audit failed')
    scene=FixedScene(model)
    filt=MapFilter(native.model_from_meshes({'hangar':native.stl_bytes(native.HANGAR)}),az,el)
    for seq in range(surveys):
        sweep(source,job/f'pass{seq}',seq,prepared,scene,filt,progress,allocator,adapter)
    del scene,filt,prepared,model
    manifest=baseline(job,surveys)
    manifest['power_ledger']=begin(surveys,power)
    manifest['physical_schedule']='R14 external-only nominal engineering; all 15 heads powered during fixed phase; no recharge credit'
    manifest['duration_s']=manifest['power_ledger']['elapsed_s']
    iteration=0
    while True:
        if (job/'stop.request').exists():
            reason='Operator stop before adaptive stage';break
        if max(window_allowance(manifest['power_ledger'],sid,COARSE_SECONDS,DETAIL_SECONDS)
               for sid in manifest['installed_ids'])<1:
            reason='Modeled scanner battery allowance exhausted';break
        if shutil.disk_usage(job).free<FLOOR+PRIMARY_SPARE+250_000_000:
            reason='Adaptive fixed evidence storage reserve';break
        survey=job/f'survey-{iteration:03d}'
        survey.mkdir()
        manifest['manifest_path']=str(survey/'run.json')
        save(survey/'run.json',manifest)
        tick=time.monotonic()
        sample,rows,stride=sample_reference(manifest,progress)
        patches,unresolved=planner_index(manifest,sample,rows,stride)
        index_hash=hashlib.sha256()
        for value in patches.values():
            index_hash.update(np.ascontiguousarray(value))
        save(survey/'planning-index.json',dict(manifest_sha256=digest(survey/'run.json'),stride=stride,
             rows=len(rows),sample_sha256=hashlib.sha256(sample).hexdigest(),
             patch_sha256=index_hash.hexdigest(),patch_count=len(patches['rows']),unresolved_patches=unresolved,
             measured_only=True))
        selection=plan(manifest,patches,count=adapter.anchor_count,window_count=adapter.logical_windows)
        selection=suppress_repeat_centers(selection,manifest)
        selection.update(source_sha256=digest(survey/'run.json'),patch_sha256=index_hash.hexdigest())
        del sample,rows,patches
        elapsed=time.monotonic()-tick
        manifest['power_ledger']=powered_idle(manifest['power_ledger'],elapsed)
        manifest['duration_s']=manifest['power_ledger']['elapsed_s']
        selection['planning_idle_wall_s']=elapsed
        selection=allocation(selection,manifest['power_ledger'],allocation_windows,survey,allocator=allocator)
        manifest['manifest_path']=str(survey/'capture-baseline.json')
        save(survey/'capture-baseline.json',manifest)
        save(survey/'detail-plan.json',selection)
        progress(f'R14 adaptive stage {iteration}: {len(selection["windows"])} native windows; '
                 f'{selection.get("new_predicted",{})}')
        if not selection['windows']:
            reason='No additional measured native support or remaining permissible energy';break
        if (job/'stop.request').exists():
            reason='Operator stop before detail capture';break
        path=job/f'detail-{iteration:03d}'
        result=capture(source,Path(manifest['manifest_path']),survey/'detail-plan.json',path,progress,adapter,allocator)
        if not result['points']:
            manifest['detail_attempts']=[*manifest.get('detail_attempts',[]),dict(root=str(path),
                  sha256=digest(path/'result.json'),status=result['status'])]
            reason='Measured storage guard before first native detail window'
        else:
            manifest=detail_stage(manifest,path)
            reason='Storage-limited measured prefix'
        manifest['power_ledger']=result['power_ledger']
        manifest['duration_s']=manifest['power_ledger']['elapsed_s']
        if not result['points'] or result['status']!='complete':break
        iteration+=1
    manifest['adaptive_stop']=reason
    progress('R14 fixed detail phase complete: '+reason)
    return manifest
