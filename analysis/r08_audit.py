"""Read-only, whole-object Release 08 verification. No writes to any run directory."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import time
from datetime import datetime

import numpy as np

from . import stream_eval as se
from .stream_pipeline import angles, project, WIRE
from .stream_provenance import station_metadata, native_grid, get
from .stream_eval import check, sha, read_json as read

IDS=[1,*range(3,10),*range(11,18)]
HERE=Path(__file__).resolve().parent
REF=HERE.parent/'public/models/b787_10.stl'


def score_instance():
    s=se.Score(REF,workers=1)
    check(sha(REF)=='cb5801c67d1f62e6613a1ff15d5ea2f5dca1973844ff40ac70bd8271c1eb5711',
          'Reference changed')
    check(hashlib.sha256(s.surface.astype('<f8')).hexdigest()=='e3fb185c83a3c90452ee65d8caf7263c0eb44e131d1e7842c64f3ce8123131fe','Different draw IDs')
    return s


def corrected(xyz,fit):
    if not fit['accepted']:
        return xyz
    center=np.asarray(fit['origin'])
    local=xyz-center
    scale=(1+fit['offset_m']/np.linalg.norm(local,axis=1))/(1+fit['scale_ppm']*1.e-6)
    return ((local*scale[:,None])@np.asarray(fit['rotation_delta']).T+
            center+fit['translation_m']).astype('<f4')


def seal(root,seq):
    run=read(root/'run.json')
    h=read(root/'fixed-stage.json')
    req=read(root/'request.json')
    check(sha(root/'request.json')==h['request_sha256'] and req['upload_sha256']==sha(REF),
          'Input mismatch')
    check(station_metadata(run)==IDS and run['layout']=='trial-p40-gst-r08' and
          run['sequence']==seq==req['sequence'] and not run['collisions'],'Physical layout')
    native_grid(root,run)
    seats=read(root/'physics-seating.json')
    check(seats['verified'] and not seats['collisions'] and len(seats['planned_seating'])==45,'Seats')
    for file in ['run.json','physics-seating.json','evidence/mobile_support.npz']:
        check(sha(root/file)==h['sha256'][file],'Stale '+file)
    return run,h['sha256']


def calibrated(root,seq,cache):
    # Replay the measured-only fit without giving it the reference, samples or scores.
    from rebuild.r08_calibration import calibrate
    start=time.monotonic()
    s=score_instance()
    raw,h=seal(root,seq)
    measurements=[]
    payload=hashlib.sha256()
    with (root/'scan.ply').open('rb') as f:
        check(se.header(f,root/'scan.ply')==raw['points'],'Raw PLY count')
        size=f.tell()
        f.seek(0)
        payload.update(f.read(size))
        for st in raw['stations']:
            check(st['offset']==s.total,'Station order')
            nav=get(root,st['evidence'])
            check(sha(nav)==h[st['evidence']],'Navigation changed')
            pose=angles(nav)
            with np.load(nav,allow_pickle=False) as z:
                fit=calibrate(z,st)
            wire=hashlib.sha256()
            xyz=hashlib.sha256()
            last=-1
            with get(root,st['retained']).open('rb') as data:
                for i in range(0,st['points'],se.BLOCK):
                    n=min(se.BLOCK,st['points']-i)
                    rec=np.fromfile(data,dtype=WIRE,count=n)
                    ix=rec['index']
                    d=rec['range']
                    check(len(rec)==n and int(ix[0])>last and (ix[1:]>ix[:-1]).all()
                          and int(ix[-1])<80555*32446 and np.all((d>=.4)&(d<=120.)),'Ray data')
                    last=int(ix[-1])
                    wire.update(rec)
                    p=project(rec,pose)
                    b=f.read(12*n)
                    check(p.tobytes()==b,'XYZ does not reconstruct')
                    payload.update(b)
                    q=corrected(p,fit)
                    xyz.update(q)
                    s.update(q)
                check(not data.read(1) and wire.hexdigest()==h[st['retained']],'Record digest')
            measurements.append(dict(id=st['id'],points=st['points'],xyz_sha256=xyz.hexdigest(),
                                     accepted_fit=bool(fit['accepted'])))
            print('Reconstructed',seq,st['id'],s.total,round(time.monotonic()-start,1),flush=True)
        check(not f.read(1) and payload.hexdigest()==h['scan.ply'],'Raw cloud digest')
    metadata=dict(pass_id=seq,sha256=sha(root/'fixed-stage.json'),stations=measurements,
                  total=s.total,accepted=s.accepted,ss=s.sum_sq,elapsed=time.monotonic()-start)
    bits=np.stack([np.packbits(s.best<=r/1000) for r in se.RADII])
    metadata['bits_sha256']=hashlib.sha256(bits).hexdigest()
    with cache.open('xb') as fd:
        np.savez_compressed(fd,bits=bits,metadata=json.dumps(metadata))


def verify(job,out,caches,mobile=False):
    s=score_instance()
    scan=read(out/'run.json')
    digest=hashlib.sha256()
    confirmed=[]
    with (out/'scan.ply').open('rb') as f:
        check(se.header(f,out/'scan.ply')==scan['points'],'Calibrated count')
        size=f.tell()
        f.seek(0)
        digest.update(f.read(size))
        for seq,cache in enumerate(caches):
            folder=job/f'pass{seq}'
            with np.load(cache,allow_pickle=False) as d:
                meta=json.loads(str(d['metadata']))
                bits=d['bits']
            check(hashlib.sha256(bits).hexdigest()==meta['bits_sha256'],'Audit cache digest')
            log=scan['passes'][seq]
            check(meta['pass_id']==log['sequence']==seq and meta['sha256']==log['fixed_stage_sha256']
                  ==sha(folder/'fixed-stage.json') and len(log['stations'])==len(meta['stations'])==15,'Pass identity')
            for candidate,rec in zip(meta['stations'],log['stations']):
                check(rec['offset']==s.total and candidate['id']==rec['id'] and
                      rec['points']==candidate['points'] and candidate['accepted_fit']==rec['fit']['accepted'],'Station metadata')
                calc=hashlib.sha256()
                for i in range(0,rec['points'],se.BLOCK):
                    size=min(se.BLOCK,rec['points']-i)*12
                    block=f.read(size)
                    check(len(block)==size,'Incomplete calibrated PLY')
                    calc.update(block)
                    digest.update(block)
                check(calc.hexdigest()==candidate['xyz_sha256']==rec['xyz_sha256'],'Calibrated byte mismatch')
                s.total+=rec['points']
            s.sum_sq+=meta['ss']
            s.accepted+=meta['accepted']
            for r,b in zip(se.RADII,bits):
                mask=np.unpackbits(b).astype(bool)
                s.best[mask]=np.minimum(s.best[mask],r/1000)
            confirmed.append(dict(sequence=seq,accepted_fits=sum(k['accepted_fit'] for k in meta['stations']),
                 processing_s=meta['elapsed'],fixed_stage_sha256=meta['sha256'],receipt_sha256=sha(cache)))
        check(s.total==scan['points'] and not f.read(1),'Missing or extra pass data')
    result=dict(mesh_sha256=sha(REF),fixed=s.summary(),verified=confirmed,
        scan_sha256=digest.hexdigest(),run_sha256=sha(out/'run.json'),
        sample_sha256=hashlib.sha256(s.surface.astype('<f8')).hexdigest(),
        protocol='Identity, seed 42, 1M area samples, inclusive radii, exclude >100 mm')
    if mobile:
        from rebuild import merged_stream
        mobile_cloud=out/'mobile.ply'
        fusion=read(out/'fusion.json')
        for block in se.blocks(mobile_cloud):
            s.update(block)
        check(fusion['fixed_points']==scan['points'] and fusion['merged_points']==s.total,'Fusion total')
        stream=merged_stream.load(out,out/merged_stream.INDEX)
        check(fusion['sha256']=={'scan.ply':result['scan_sha256'],'mobile.ply':sha(mobile_cloud)},'Measured files changed')
        full=hashlib.sha256()
        with stream.open('rb') as merged:
            check(se.header(merged,stream)==s.total,'Merged count')
            head=merged.tell()
            merged.seek(0)
            full.update(merged.read(head))
            for p in [out/'scan.ply',mobile_cloud]:
                for xyz in se.blocks(p):
                    payload=merged.read(xyz.nbytes)
                    check(payload==xyz.tobytes(),'Merged payload')
                    full.update(payload)
            check(not merged.read(1),'Extra payload')
        check(full.hexdigest()==stream.digest,'Merged digest')
        result.update(merged=s.summary(),mobile_sha256=sha(mobile_cloud),merged_sha256=stream.digest)
    result['time']=datetime.now().astimezone().isoformat()
    receipt=HERE/'history'/(datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'-r08-verified.json')
    with receipt.open('x') as fd:
        json.dump(result,fd,allow_nan=False,indent=2)
    print(receipt,json.dumps(result,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('job',type=Path)
    p.add_argument('cache',type=Path)
    p.add_argument('--pass-id',type=int,choices=(0,1))
    p.add_argument('--mobile',action='store_true')
    args=p.parse_args()
    args.cache.mkdir(exist_ok=True,parents=True)
    caches=[args.cache/f'pass{i}.npz' for i in range(2)]
    if args.pass_id is not None:
        calibrated(args.job/f'pass{args.pass_id}',args.pass_id,caches[args.pass_id])
    else:
        verify(args.job,args.job/'combined',caches,args.mobile)
