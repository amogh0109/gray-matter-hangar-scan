"""Read-only offline scoring of predetermined station prefixes. Never used by estimation."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from stream_eval import header, sha, check, read_json
from stream_replicates import Hits, samples, igl

RUN='edc4a7e5d4bd0ad6ec7603dc'
PREFIX=(4,8,9,12,14,16)

def measure(run, output, fit=None, export=None):
    start=time.monotonic()
    source=read_json(run/'summary.json')
    manifest=read_json(run/'run.json')
    check(run.parent.name==RUN and sha(run/'run.json')==source['run_sha256']=='db0c80d70a52b018385806c74c4963e6c2de48a8f15216a768e34f955d9ad3f9','run identity')
    mesh=Path('public/models/b787_10.stl')
    v,f=igl.read_triangle_mesh(str(mesh))
    draw,area=samples(v,f,42)
    sample_hash=hashlib.sha256(draw).hexdigest()
    check(sample_hash=='e3fb185c83a3c90452ee65d8caf7263c0eb44e131d1e7842c64f3ce8123131fe','draw identity')
    hit=Hits(draw)
    result=dict(run=RUN,sample_sha256=sample_hash,mesh_sha256=sha(mesh),seed=42,
                area_m2=area,n=len(draw),stages=[],files={},fit_sha256=sha(fit) if fit else None)
    transform=None
    if fit:
        from coverage07_wall_fit import transform
        models=read_json(fit)
        check(models['manifest']==source['run_sha256'],'fit source')
    def record(label):
        row=dict(stage=label,points=n,hits3=int((hit.flags==2).sum()),hits100=int((hit.flags>=1).sum()),
                 elapsed_s=round(time.monotonic()-start,3))
        result['stages'].append(row)
        print(row,flush=True)
        hit.refresh()
    n=0
    masks={}
    for name,field,stations in [('scan.ply','fixed',manifest['stations']),
                                ('mobile.ply','mobile',[dict(points=source['mobile_points'])])]:
        path=run/name
        digest=hashlib.sha256()
        payload=hashlib.sha256()
        with path.open('rb') as stream:
            size=header(stream,path)
            pos=stream.tell()
            stream.seek(0)
            digest.update(stream.read(pos))
            for i,station in enumerate(stations,1):
                if field=='fixed':
                    check(n==station['offset'],'offset')
                    sid=station['id']
                    check(sid==i+(i>=10),'station ordering')
                left=station['points']
                while left:
                    count=min(left,100000)
                    block=stream.read(12*count)
                    check(len(block)==12*count,'size')
                    digest.update(block)
                    p=np.frombuffer(block,'<f4').reshape(-1,3)
                    if transform and field=='fixed':
                        p=transform(p,models['models'][str(sid)])
                    check(np.isfinite(p).all(),'finite XYZ')
                    payload.update(p)
                    hit.add(p)
                    n+=count
                    left-=count
                if field=='mobile' or i in PREFIX:
                    record('fixed_'+str(i) if field=='fixed' else 'merged_frozen_mobile')
            check(not stream.read(1) and digest.hexdigest()==source[field+'_sha256'],'cloud digest')
        result['files'][name]=dict(source_sha256=digest.hexdigest(),evaluated_xyz_sha256=payload.hexdigest(),points=size)
        masks['fixed' if field=='fixed' else 'merged']=hit.flags.copy()
    check(n==source['merged_points']==702246350,'count')
    if not fit:
        check([(r['hits3'],r['hits100']) for r in result['stages'][-2:]]==[(902338,998960),(903073,999325)],'control')
    if export:
        prior=read_json(Path(__file__).parent/'history'/'20261217-prefix07-refit.json')
        check(fit and prior['fit_sha256']==result['fit_sha256'] and prior['files']==result['files'],'different fit')
        for a,b in zip(prior['stages'],result['stages'],strict=True):
            check(all(a[k]==b[k] for k in ('points','hits3','hits100')),'different result')
        with export.open('xb') as f:
            np.savez_compressed(f,**masks)
        result.update(hitset_sha256=sha(export))
    with output.open('x') as f:
        json.dump(result,f,indent=2)
    print('verified',output,flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('run',type=Path)
    p.add_argument('output',type=Path)
    p.add_argument('--fit',type=Path)
    p.add_argument('--export',type=Path)
    a=p.parse_args()
    measure(a.run,a.output,a.fit,a.export)
