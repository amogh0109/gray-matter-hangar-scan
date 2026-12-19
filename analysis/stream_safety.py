"""Offline-only audit for a single uninterrupted native acquisition.

No candidate, staging or simulator reads. The fixed PLY is published atomically
before the proposal. Merged measurements require the atomic final summary.
"""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import time
import numpy as np

if __package__:
    from . import stream_eval as se
else:
    import stream_eval as se
from stream_provenance import station_metadata,native_grid,get
from stream_pipeline import records,angles,project,GRID
from stream_union import freeze,load_cache,resolve_cache,HERE
from stream_delta import pair

PROFILE='rbkairos-safety-d435f'


def run_name(root):
    """Preserve the job identifier for sealed private-v1/<job>/result directories."""
    if root.name=='result' and root.parent.parent.name=='private-v1':
        key=root.parent.name
        se.check(len(key)==24 and all(c in '0123456789abcdef' for c in key),'Invalid job identifier')
        return key
    return root.name


def ready(path,deadline):
    while not path.is_file():
        se.check(time.monotonic()<deadline,'Run output did not arrive')
        time.sleep(10)
    # Proposal is copied after the atomic PLY publication.
    if path.name=='proposal.json':
        time.sleep(1)
    se.read_json(path)


def save(report,kind):
    now=datetime.now().astimezone()
    report['time']=now.isoformat()
    file=HERE/'history'/(now.strftime('%Y%m%d-%H%M%S-%f-')+kind+'-'+report['run']+'.json')
    with file.open('x',encoding='utf8') as stream:
        json.dump(report,stream,allow_nan=False,indent=2)
    se.check(se.read_json(file)==report,'Failed readback')
    print(file,flush=True)
    print(json.dumps(report.get('merged',report['fixed']),indent=2),flush=True)
    return file


def verify_release(root,expected,release=None):
    release=root.parent.parent if release is None else Path(release).resolve(strict=True)
    path=release/'files.json'
    se.check(se.sha(path)==expected,'Unexpected release')
    files=se.read_json(path)
    for name,digest in files.items():
        se.check(se.sha(get(release,name))==digest,'Source differs from manifest '+name)
    return len(files)


def restore(score,prior,mesh_digest,xyz_digest,source):
    """Only identical immutable XYZ streams and identical protocols may reuse distances."""
    if prior is None:
        return False
    base=se.read_json(prior)
    if (xyz_digest!=base['xyz_sha256'] or mesh_digest!=base['mesh_sha256']
            or base['sources']!=source):
        return False
    m,bits=load_cache(resolve_cache(base['cache_file']))
    se.check(m['role']=='fixed' and m['mesh_sha256']==mesh_digest and
             m['sources']==source and m['audit']==base['provenance'] and
             m['cloud_sha256']==xyz_digest,'Incorrect comparison cache')
    score.total,score.accepted,score.sum_sq=m['total'],m['accepted'],m['sum_sq']
    for radius,row in reversed(list(zip(se.RADII,bits))):
        score.best[np.unpackbits(row).astype(bool)]=radius/1000
    se.check(score.summary()==base['fixed'],'Cached counts inconsistent')
    return True


def fixed(root,mesh,prior,manifest,release=None):
    start=time.monotonic()
    verified=verify_release(root,manifest,release)
    run=se.read_json(root/'run.json')
    ids=station_metadata(run)
    se.check(len(ids)==16 and run['model']=='Leica ScanStation P40' and
             run['mobile_profile']==PROFILE and run['profile']=='1/1','Unexpected setup')
    if 'depth_noise_profile' in run:
        se.check(run['depth_noise_profile']=='d435f-envelope-v1','Unrecognized camera response')
    native_grid(root,run)
    seats=se.read_json(root/'physics-seating.json')
    se.check(seats['verified'] and not seats['collisions'] and len(seats['planned_seating'])==48,
             'Support collision or missing seat')
    navhash,rawhash={},{}
    cloud=root/'scan.ply'
    payload,filehash=hashlib.sha256(),hashlib.sha256()
    n=0
    with cloud.open('rb') as f:
        total=se.header(f,cloud)
        offset=f.tell()
        f.seek(0)
        filehash.update(f.read(offset))
        for s in run['stations']:
            se.check(s['offset']==n,'Incorrect fixed offset')
            before=n
            nav=get(root,s['evidence'])
            navhash[s['evidence']]=se.sha(nav)
            pose=angles(nav)
            np.testing.assert_array_equal(s['xyz'],pose[0])
            np.testing.assert_array_equal(s['rotation'],pose[1])
            raw=hashlib.sha256()
            for _,x in records(get(root,s['retained'])):
                raw.update(x)
                xyz=project(x,pose)
                saved=f.read(xyz.nbytes)
                se.check(saved==xyz.tobytes(),'Fixed reconstruction mismatch')
                filehash.update(saved)
                payload.update(saved)
                n+=len(x)
            rawhash[s['retained']]=raw.hexdigest()
            se.check(n-before==s['points'],'Wrong station size')
            print(datetime.now(),'verified S%02d'%s['id'],n,flush=True)
        se.check(total==n==run['points'] and not f.read(1),'Wrong native PLY size')
    sources=[dict(role='fixed',file='scan.ply',points=n,sha256=filehash.hexdigest())]
    digest=se.sha(mesh)
    score=se.Score(mesh,workers=1)
    matched=restore(score,prior,digest,payload.hexdigest(),sources)
    if not matched:
        print('Computing full exact distances',flush=True)
        check=hashlib.sha256()
        for i,block in enumerate(se.blocks(cloud)):
            check.update(block)
            score.update(block)
            if i%300==0:
                print(datetime.now(),'distance checks',score.total,flush=True)
        se.check(check.digest()==payload.digest() and score.total==n,'Fixed input changed')
    se.check(se.sha(mesh)==digest,'Changed scoring mesh')
    evidence=dict(fixed_reconstructed=n,mobile_reconstructed=0,full_depth_images=0,
        profile=run['profile'],installed_ids=ids,layout=run['layout'],sequence=run.get('sequence',0),
        grid=list(GRID),model=run['model'],station_files_sha256=navhash,
        retained_files_sha256=rawhash,run_sha256=se.sha(root/'run.json'),
        acquisition=run['acquisition'],collisions=run['collisions'],
        release_sha256=manifest,release_files_checked=verified,mobile_profile=PROFILE,
        navigation_sha256=se.sha(root/'evidence/mobile_support.npz'),
        sample_xyz_f64le_sha256=hashlib.sha256(score.surface.astype('<f8',copy=False)).hexdigest(),
        readiness='atomic scan.ply publication followed by proposal.json',
        identical_measurement_cache_sha256=se.sha(prior) if matched else None,
        support_audit=dict(file='physics-seating.json',sha256=se.sha(root/'physics-seating.json'),
          verified=seats['verified'],planned_count=len(seats['planned_seating']),
          raw_count=len(seats['raw_events']),collisions=seats['collisions']))
    if 'depth_noise_profile' in run:
        evidence['depth_noise_profile']=run['depth_noise_profile']
    file=freeze(score,root,digest,payload.hexdigest(),sources,'fixed',evidence)
    return save(dict(run=run_name(root),mesh_sha256=digest,sources=sources,block_size=se.BLOCK,
        fixed=score.summary(),xyz_sha256=payload.hexdigest(),provenance=evidence,cache_file=file.name,
        protocol='World metres, identity, seed 42, 1M full area. Exclude >100 mm. '
                 'Inclusive 3 and 100 mm nearest accepted point.',
        processing_wall_s=round(time.monotonic()-start,3)),'safety-fixed')


def final(root,mesh,path,manifest,release=None):
    report=se.read_json(root/'summary.json')
    base=se.read_json(path)
    se.check(report['mobile_profile']==PROFILE and base['run']==run_name(root) and
             report['fixed_sha256']==base['sources'][0]['sha256'],'Unexpected fixed output')
    files={'run':'run.json','motion':'mobile.json','physics':'mobile-physics-motion.bin',
           'fusion':'fusion.json','camera':'camera/index.json','safety':'safety-sensors.json',
           'instrument':'instrument.json'}
    for key,name in files.items():
        se.check(report[key+'_sha256']==se.sha(root/name),'Wrong final digest '+name)
    if 'energy_sha256' in report:
        files['energy']='energy.json'
        se.check(se.sha(root/'energy.json')==report['energy_sha256'],'Energy evidence changed')
    if 'mission_sha256' in report:
        files['mission']='mission.json'
        se.check(se.sha(root/'mission.json')==report['mission_sha256'],'Mission evidence changed')
    se.check(manifest==base['provenance']['release_sha256'] and
             verify_release(root,manifest,release)==base['provenance']['release_files_checked'],
             'Release changed during execution')
    data=pair(root,mesh,path)
    data['run']=run_name(root)
    selected=se.read_json(root/'run.json').get('depth_noise_profile')
    se.check(data['provenance'].get('depth_noise_profile')==selected==
             base['provenance'].get('depth_noise_profile') and
             report.get('depth_noise_profile')==selected and
             report.get('sensor_config_sha256')==data['provenance'].get('sensor_config_sha256'),
             'Changed camera model')
    se.check(data['provenance']['sample_xyz_f64le_sha256']==base['provenance']['sample_xyz_f64le_sha256']
             and data['sha256']['merged.ply']==report['merged_sha256']
             and data['sha256']['mobile.ply']==report['mobile_sha256'],'Sample or output changed')
    data['provenance'].update(release_sha256=manifest,summary_sha256=se.sha(root/'summary.json'),
                              summary_digest_checks=files)
    data['summary']=report
    return save(data,'safety-pair')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for k in ('root','mesh'):
        parser.add_argument(k,type=Path)
    parser.add_argument('--manifest',required=True)
    parser.add_argument('--release',type=Path,help='Trusted code directory when storage is separate')
    parser.add_argument('--prior',type=Path)
    parser.add_argument('--baseline',type=Path)
    args=parser.parse_args()
    root=args.root.resolve()
    deadline=time.monotonic()+4500
    ready(root/'proposal.json',deadline)
    baseline=args.baseline or fixed(root,args.mesh,args.prior,args.manifest,args.release)
    ready(root/'summary.json',deadline)
    final(root,args.mesh,baseline,args.manifest,args.release)
