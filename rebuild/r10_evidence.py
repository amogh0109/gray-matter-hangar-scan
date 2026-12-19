"""Ordered fixed-only native measurement manifest for R10.

Fresh surveys and adaptive windows use the same reader. Prior mobile clouds,
control windows and evaluator artifacts are never treated as fixed inputs.
"""
from pathlib import Path
import hashlib
import json
import numpy as np
from .r08_capture import digest,save,require,IDS
from .r08_fixed import inspect,correct_pose
from . import r08_compact as compact
from .r09_detail_plan import disjoint,COLS,ROWS,WIDTH
from .merged_stream import header
from .r10_native_store import Records,MODE


def read(path):
    return json.loads(Path(path).read_bytes())


def inside(root,name):
    root=Path(root).resolve(strict=True)
    path=(root/name).resolve(strict=True)
    require(path.is_relative_to(root) and path.is_file(),'Evidence path escaped its stage')
    return path


def baseline(job,passes):
    """Pin metadata of sealed full native passes; raw payload is verified while streaming."""
    job=Path(job).resolve(strict=True)
    require(passes in (1,2),'Expected one or two sealed full surveys')
    total=0
    stages=[]
    spans=[]
    build_hashes=None
    for seq in range(passes):
        root=job/f'pass{seq}'
        request,run,hashes=inspect(root,seq)
        require(request['engine']==run['engine']=='mujoco_warp.rays' and run['compact']
                and request['grid']==[COLS,ROWS] and request['profile']=='1/1','Unexpected full survey')
        if seq:
            require(request['upload_sha256']==stages[0]['upload_sha256'],'Changed upload')
            require(request['source_hashes']==build_hashes,'Changed physical source between surveys')
            require(run.get('hardware_profile')==first.get('hardware_profile'),'Changed fixture power profile')
            require(run.get('physical_layout_sha256')==first.get('physical_layout_sha256'),'Changed physical layout between surveys')
        else:
            build_hashes=request['source_hashes']
        stages.append(dict(root=str(root),seal=digest(root/'fixed-stage.json'),
                           request=digest(root/'request.json'),upload_sha256=request['upload_sha256'],
                           points=run['points'],duration_s=run['duration_s']))
        for row in run['stations']:
            raw=Path(row['raw_path']) if row.get('storage')==MODE else compact.retained_path(root,row)
            if run.get('hardware_profile'):
                roots=run['storage_admission'].get('storage_roots',[f'{d}:/GrayMatter-runs' for d in 'CDF'])
                expected={(Path(p)/job.name/f'pass{seq}'/'native').resolve() for p in roots}
                require(raw.resolve().parent in expected and Path(row['record_index']).resolve().parent==raw.resolve().parent,
                        'Powered native head escaped its allocated volume')
            require(digest(root/row['evidence'])==hashes[row['evidence']],'Incomplete full survey calibration')
            with Records(dict(row,raw_path=str(raw),raw_sha256=row['measured_sha256'])):
                pass
            require(row['fit']['accepted'] and row['measured_sha256']==hashes[row['retained']]
                    and row['fit']['measurement_sha256']==hashes[row['evidence']],'Uncalibrated native sweep')
            eye,R=correct_pose(np.asarray(row['xyz']),np.asarray(row['rotation']),row['fit'])
            spans.append(dict(row,kind='dome',stage=str(root),raw_path=str(raw.resolve()),
                raw_sha256=row['measured_sha256'],offset=total,xyz=eye.tolist(),rotation=R.tolist()))
            total+=row['points']
        if seq==0:
            first=run
    require(total==sum(s['points'] for s in stages),'Full survey count')
    manifest=dict(format='r10-native-v1',engine='mujoco_warp.rays',compact=True,
        layout=first['layout'],installed_ids=first['installed_ids'],upload_sha256=stages[0]['upload_sha256'],
        points=total,spans=spans,stations=spans[:len(IDS)],stages=stages,details=[],build_hashes=build_hashes,
        duration_s=sum(s['duration_s'] for s in stages),acquisition=first['acquisition'],
        source_run_sha256=digest(job/'combined/run.json') if (job/'combined/run.json').exists() else None)
    if 'hardware_profile' in first:
        manifest.update(hardware_profile=first['hardware_profile'],layout_variant=first['layout_variant'],
            physical_layout_sha256=first['physical_layout_sha256'],installed_layout=first['installed_layout'])
        manifest['storage_admission']=first['storage_admission']
    return manifest


def detail_stage(base,folder):
    """Validate a target-only detail campaign against the frozen same-upload baseline."""
    folder=Path(folder).resolve(strict=True)
    result=read(folder/'result.json')
    require(not any(Path(d['root'])==folder for d in base['details']),'Repeated detail campaign directory')
    require(result['engine']=='mujoco_warp.rays' and result['grid']==[COLS,ROWS]
            and result['layout']==base['layout'] and result['source_sha256']==base['upload_sha256'],
            'Detail scene/grid differs from full survey')
    require(result['build_hashes']==base['build_hashes'],'Changed scene build identity')
    if base.get('hardware_profile'):
        require(result.get('hardware_profile')==base['hardware_profile'] and
                result.get('physical_layout_sha256')==base['physical_layout_sha256'],'Changed powered fixture profile/layout')
    require(result['baseline_sha256'] in (base['source_run_sha256'],digest(base['manifest_path']) if base.get('manifest_path') else None),
            'Detail stage belongs to a different fixed baseline')
    require(result['plan_sha256']==digest(folder/'plan.json'),'Changed frozen measurement plan')
    plan=read(folder/'plan.json')
    if result.get('proposed_plan_sha256'):
        proposal=folder/'proposed-plan.json'
        require(digest(proposal)==result['proposed_plan_sha256']==plan['proposed_plan_sha256'] and
                plan['windows']==read(proposal)['windows'][:plan['executed_prefix_length']],
                'Changed logical stage proposal or executed prefix')
    if 'pairs' in plan:
        targets=[p['target'] for p in plan['pairs']]
    else:
        targets=plan['windows']
    planned={(int(w['sid']),tuple(w['window'])):w for w in targets}
    seats=read(folder/'physics-seating.json')
    require(seats['verified'] and not seats['collisions'] and len(seats['planned_seating'])==45,'Fixture audit failed')
    if result.get('prior_sha256'):
        require(result['prior_sha256'] in [d['result_sha256'] for d in base['details']],
                'Missing earlier detail campaign')
    if 'campaign_sha256' in result:
        require(result['campaign_sha256']==[d['result_sha256'] for d in base['details']],
                'Incomplete or reordered adaptive campaign')
    if 'coarse_noise_sequence' in result:
        require(result['coarse_noise_sequence']==1000+len(base['details']),
                'Incorrect fresh calibration sequence')
    already=[s for s in base['spans'] if s['kind']=='window']
    extra=[]
    validated_nav={}
    total=base['points']
    margin=float(result['measured_fixture_margin_m'])
    for row in result['points']:
        if row['branch']!='target' and not (result.get('prior_sha256') and row['branch'].startswith('adaptive')):
            continue
        external=result.get('external_payloads',{}).get(row['raw'])
        if external:
            require(base.get('hardware_profile')=='r11-geb271-v1' and row.get('storage')==MODE,
                    'Unexpected external detail measurement')
            raw=Path(external['path']).resolve(strict=True)
            roots=base.get('storage_admission',{}).get('storage_roots',[f'{d}:/GrayMatter-runs' for d in 'CDF'])
            expected={(Path(p)/folder.parent.name/folder.name/'native').resolve() for p in roots}
            require(raw.parent in expected and
                    raw.name==row['raw'] and raw==Path(row['raw_path']).resolve(strict=True) and
                    external['encoded_sha256']==row['encoded_sha256'] and digest(raw)==row['encoded_sha256'],
                    'External adaptive payload path or digest changed')
        else:
            raw=inside(folder,row['raw'])
            if row.get('raw_path'):require(raw==Path(row['raw_path']).resolve(strict=True),'Changed local raw path')
        calibration=folder
        origin_record=result.get('calibration_sources',{}).get(str(row['id']))
        inherited=(origin_record=='prior' or isinstance(origin_record,dict) and origin_record.get('source')=='campaign')
        if inherited:
            matches=[p for p in already if p['id']==row['id'] and p['evidence']==row['evidence']
                     and p['fit']==row['fit']]
            if isinstance(origin_record,dict):
                matches=[p for p in matches if Path(p.get('calibration_stage',p['stage']))==Path(origin_record['root'])]
            require(matches,'Missing inherited measured coarse pose')
            calibration=Path(matches[0].get('calibration_stage',matches[0]['stage']))
        nav=inside(calibration,row['evidence'])
        if nav not in validated_nav:
            validated_nav[nav]=digest(nav)
        if 'coarse_noise_sequence' in result:
            with np.load(nav,allow_pickle=False) as measured_pose:
                require(int(measured_pose['noise_sequence'])==result['coarse_noise_sequence'],
                        'Changed fresh coarse acquisition sequence')
        c0,c1,r0,r1=row['window']
        key=(row['id'],tuple(row['window']))
        require(key in planned,'Return outside frozen target plan')
        cells=planned[key].get('window_cells',WIDTH**2)
        require(row['id'] in IDS and 0<=c0<c1<=COLS and 0<=r0<r1<=ROWS and
                row['rays']==(c1-c0)*(r1-r0)==cells and 0<=row['points']<=row['valid']<=row['rays'],
                'Incomplete native detail rectangle')
        overlap=[p for p in already if p['id']==row['id'] and not disjoint(p['window'],row['window'])]
        if overlap:
            require(planned[key].get('reobserve') and row.get('reobserve')
                    and all(row.get('noise_sequence')!=p.get('noise_sequence') for p in overlap),
                    'Repeated detail rays without a frozen independent reobservation')
        require(all(p['id']!=row['id'] or disjoint(p['window'],row['window']) for p in extra),
                'Overlapping detail windows in the same acquisition')
        require(all(row['raw_sha256']!=p['raw_sha256'] or not row['points'] for p in already+extra),
                'Duplicate retained measurement payload')
        require(row['fit']['accepted'] and validated_nav[nav]==row['fit']['measurement_sha256'],'Missing calibrated native detail')
        if row.get('storage')==MODE:
            idx=Path(row['record_index']).resolve(strict=True)
            if external:
                require(idx.parent==raw.parent and idx==Path(external['index']).resolve(strict=True) and
                        external['record_index_sha256']==row['record_index_sha256'],'Changed external adaptive index path')
            else:require(idx.is_relative_to(folder) and result['sha256'][idx.name]==row['record_index_sha256'],
                         'Changed local compact adaptive index')
            require(digest(idx)==row['record_index_sha256'],'Changed compact adaptive index')
            with Records(dict(row,raw_path=str(raw))):pass
            wire_hash=row['encoded_sha256']
        else:
            require(raw.stat().st_size==8*row['points'],'Missing raw native detail')
            wire_hash=row['raw_sha256']
        require((external['encoded_sha256'] if external else result['sha256'][row['raw']])==wire_hash and
                (inherited or result['sha256'][row['evidence']]==row['fit']['measurement_sha256']),
                'Changed window seal')
        eye,R=correct_pose(np.array(row['xyz']),np.array(row['rotation']),row['fit'])
        extra.append(dict(row,kind='window',stage=str(folder),calibration_stage=str(calibration),
                          raw_path=str(raw),offset=total,
                          xyz=eye.tolist(),rotation=R.tolist(),
                          planeRmsM=margin/3))
        total+=row['points']
    require(extra,'No target-only native windows')
    require({(s['id'],tuple(s['window'])) for s in extra}==set(planned),'Incomplete frozen adaptive plan')
    by_head={}
    for s in extra:
        by_head[s['id']]=by_head.get(s['id'],0)+1
    coarse=result.get('calibration_sources',{})
    per_window=float(result['physical_detail_per_window_s_lower'] or 3246*WIDTH**2/(COLS*ROWS))
    coarse_s=float(result['physical_coarse_s_estimate'])
    def fresh_coarse(s):
        v=coarse.get(str(s),'stage')
        return v!='prior' and not (isinstance(v,dict) and v.get('source')=='campaign')
    duration=max(sum(float(r.get('physical_detail_s_lower',per_window)) for r in extra if r['id']==s)
                 +(coarse_s if fresh_coarse(s) else 0.) for s in by_head)
    if base.get('power_ledger',{}).get('profile',{}).get('mode')=='r11-powered':
        from .r10_power import debit
        current=base['power_ledger']
        expected=debit(current,[{'sid':r['id'],'window_cells':r['rays']} for r in extra],coarse_s,per_window,
                       coarse_heads=result.get('coarse_heads'))
        require(result['power_ledger']==expected,'Powered stage timeline or debit changed')
        duration=expected['elapsed_s']-current['elapsed_s']
        require(abs(duration-result['modeled_added_duration_s'])<1e-8,'Powered stage timing differs')
    stage=dict(root=str(folder),result_sha256=digest(folder/'result.json'),windows=len(extra),
               points=total-base['points'],native_rays=sum(r['rays'] for r in extra),
               coarse_rays=result['coarse_rays'],per_head_windows=by_head,modeled_duration_s=duration)
    return dict(base,points=total,spans=[*base['spans'],*extra],details=[*base['details'],stage],
                acquisition=dict(base['acquisition'],fixture_margin_m=max(margin,base['acquisition']['fixture_margin_m'])))


def iter_xyz(manifest,chunk=500000):
    """Emit all native measured calibrated rows and verify original and logical digests."""
    require(1<=chunk<=2_000_000,'Unsafe block size')
    offset=0
    for s in manifest['spans']:
        root=Path(s['stage'])
        require(s['offset']==offset,'Native span order')
        emit=compact._projection(Path(s.get('calibration_stage',root)),s)
        h=hashlib.sha256()
        xyz=hashlib.sha256()
        last=-1
        with Records(s) as records:
            for start in range(0,s['points'],chunk):
                count=min(chunk,s['points']-start)
                rows=records.slice(start,start+count)
                ids=rows['ray_index']
                require(len(rows)==count and int(ids[0])>last and (ids[1:]>ids[:-1]).all(),
                        'Corrupted or repeated native ray indices')
                last=int(ids[-1])
                if s['kind']=='window':
                    c,r=np.divmod(ids,ROWS)
                    a,b,d,e=s['window']
                    require(((c>=a)&(c<b)&(r>=d)&(r<e)).all(),'Return outside recorded window')
                h.update(rows)
                p=emit(rows)
                xyz.update(p)
                yield offset+start,p,s
        require(h.hexdigest()==s['raw_sha256'] and xyz.hexdigest()==s['xyz_sha256'],'Native evidence hash mismatch')
        offset+=s['points']
    require(offset==manifest['points'],'Incomplete fixed stream')


def take_xyz(manifest,indices):
    indices=np.asarray(indices,dtype=np.int64)
    require(indices.ndim==1 and ((indices>=0)&(indices<manifest['points'])).all(),'Invalid source row')
    out=np.empty((len(indices),3),'<f4')
    for s in manifest['spans']:
        j=np.flatnonzero((indices>=s['offset'])&(indices<s['offset']+s['points']))
        if len(j):
            with Records(s) as records:
                out[j]=compact._projection(Path(s.get('calibration_stage',s['stage'])),s)(records.take(indices[j]-s['offset']))
    return out
