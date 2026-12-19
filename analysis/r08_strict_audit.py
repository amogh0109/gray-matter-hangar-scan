"""Isolated offline replay. One-pass preparation can trail a compact worker in read-only mode."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from .r08_audit import score_instance,corrected,IDS,se,sha,read,check,REF,HERE,angles,project,WIRE
from rebuild.merged_stream import header
ENGINE='mujoco_warp.rays'


def indexed_blocks(out,fusion):
    """Reproject each retained ID independently. No simulator import or virtual PLY reader."""
    from rebuild.r08_pixels import measured
    sensor=HERE.parent/'rebuild/r08_mr130.json'
    cal=sensor.with_name(read(sensor)['optics'])
    check(sha(sensor)==fusion['config_sha256'] and sha(cal)==fusion['optics_sha256'],'Changed optics')
    coeff=np.array(read(cal)['slope_coefficients'])
    w,h=2448,2048
    fx=np.polynomial.polynomial.polyvander((np.arange(w)+.5)/(w/2)-1,5)
    fy=np.polynomial.polynomial.polyvander((np.arange(h)+.5)/(h/2)-1,5)
    slopes=np.empty((h,w,2),'<f4')
    for k in range(2):
        mat=np.zeros((6,6))
        for degree in range(6):
            for j in range(degree+1):
                mat[degree-j,j]=coeff[degree*(degree+1)//2+j,k]
        slopes[:,:,k]=fy@mat@fx.T
    slopes=slopes.reshape(-1,2)
    count=fusion['mobile_points']
    raw=header(count).replace(b'metres Z up\n',b'metres Z up'+b' '*(12-len(str(count)))+b'\n')
    total=hashlib.sha256(raw)
    offset=0
    for i,frame in enumerate(fusion['frames']):
        check(frame['offset']==offset and frame==read(out/'mr130'/f'{i:05d}.json'),'Frame sequence')
        image,ids=measured(out,i,frame)
        T=np.array(frame['estimated_world_T_camera'])
        check(not len(ids) or frame['accepted'],'Points from rejected exposure')
        digest=hashlib.sha256()
        for start in range(0,len(ids),150000):
            ix=ids[start:start+150000]
            z=image.ravel()[ix]
            check((z>0).all(),'Invalid retained depths')
            points=(np.column_stack((slopes[ix]*z[:,None],z))@T[:3,:3].T+T[:3,3]).astype('<f4')
            digest.update(points)
            total.update(points)
            offset+=len(points)
            yield points
        check(digest.hexdigest()==frame['xyz_sha256'],'Reconstructed mobile frame')
    check(offset==count and total.hexdigest()==fusion['sha256']['mobile.ply'],'Logical mobile PLY')


def retained(root,s):
    key=f"evidence/S{s['id']:02}.bin"
    check(key==s['retained'],'Evidence key')
    if s.get('secondary'):
        check(root.parent.parent==Path('D:/GrayMatter-runs'),'Split layout')
        root=Path('F:/',*root.parts[1:])
    return root/key


def wait(file,deadline):
    while not file.is_file():
        if time.monotonic()>deadline:
            raise TimeoutError(file)
        time.sleep(4)
    return read(file)


def replay(root,seq,file,timeout):
    from rebuild.r08_calibration import calibrate
    start=time.monotonic()
    deadline=start+timeout
    s=score_instance()
    req=wait(root/'request.json',deadline)
    check(req['engine']==ENGINE and req['sequence']==seq and req['ids']==IDS and req['upload_sha256']==sha(REF)
          and req['profile']=='1/1' and req['grid']==[80555,32446] and req['rays']==15*80555*32446,'Acquisition')
    hashes={}
    rows=[]
    for sid in IDS:
        rec=wait(root/f'S{sid:02}.json',deadline)
        nav=f'evidence/S{sid:02}.npz'
        check(rec['id']==sid and rec['offset']==s.total and rec['evidence']==nav,'Station order')
        path=root/nav
        hashes[nav]=sha(path)
        pose=angles(path)
        with np.load(path) as z:
            check(rec['nav_verified']==z['ranges'].size,'Navigation taps')
            fit=calibrate(z,rec)
        check(hashes[nav]==rec['fit']['measurement_sha256'],'Measured navigation digest')
        for field,value in fit.items():
            np.testing.assert_allclose(value,rec['fit'][field],rtol=1e-8,atol=1e-10,err_msg=field)
        fit=rec['fit']
        xyz,wire=hashlib.sha256(),hashlib.sha256()
        last=-1
        with retained(root,rec).open('rb') as stream:
            for i in range(0,rec['points'],se.BLOCK):
                n=min(se.BLOCK,rec['points']-i)
                a=np.fromfile(stream,dtype=WIRE,count=n)
                ix=a['index']
                check(len(ix)==n and int(ix[0])>last and (ix[1:]>ix[:-1]).all() and
                      int(ix[-1])<80555*32446 and ((a['range']>=.4)&(a['range']<=120)).all(),'Ray row')
                last=int(ix[-1])
                wire.update(a)
                p=corrected(project(a,pose),fit)
                xyz.update(p)
                s.update(p)
            check(not stream.read(1),'Extra ray data')
        check(xyz.hexdigest()==rec['xyz_sha256'] and wire.hexdigest()==rec['measured_sha256'],'Station digest')
        hashes[rec['retained']]=wire.hexdigest()
        rows.append(rec)
        print('Reconstructed',seq,sid,s.total,round(time.monotonic()-start,1),flush=True)
    seal=wait(root/'fixed-stage.json',deadline)
    check(seal['request_sha256']==sha(root/'request.json'),'Unverified request')
    for key in ('run.json','physics-seating.json','evidence/mobile_support.npz'):
        hashes[key]=sha(root/key)
    check(hashes==seal['sha256'],'Changed evidence')
    run=read(root/'run.json')
    seats=read(root/'physics-seating.json')
    check(seats['verified'] and len(seats['planned_seating'])==45 and not seats['collisions']
          and run['stations']==rows and run['engine']==ENGINE and not run['collisions']
          and run['points']==s.total and run['sequence']==seq and run['layout']=='trial-p40-gst-r08','Stage close')
    meta=dict(total=s.total,seq=seq,sha=sha(root/'fixed-stage.json'),ss=s.sum_sq,accepted=s.accepted,
              seconds=time.monotonic()-start)
    bits=np.stack([np.packbits(s.best<=r/1000) for r in se.RADII])
    meta['bits_sha256']=hashlib.sha256(bits).hexdigest()
    tmp=file.with_suffix('.tmp')
    with tmp.open('xb') as f:
        np.savez_compressed(f,metadata=json.dumps(meta),bits=bits)
    tmp.rename(file)


def finish(job,cache,mobile):
    s=score_instance()
    out=job/'combined'
    scan=read(out/'run.json')
    check(scan['compact'] and scan['engine']==ENGINE and scan['sequence']==[0,1],'Compact calibration')
    verified=[]
    for seq in range(2):
        root=job/f'pass{seq}'
        saved=cache/f'pass{seq}.npz'
        with np.load(saved,allow_pickle=False) as f:
            meta=json.loads(str(f['metadata']))
            bits=f['bits']
        log=scan['passes'][seq]
        raw=read(root/'run.json')
        check(log['fixed_stage_sha256']==meta['sha']==sha(root/'fixed-stage.json')
              and sha(root/'run.json')==read(root/'fixed-stage.json')['sha256']['run.json']
              and meta['seq']==seq and meta['total']==log['points']==raw['points']
              and log['offset']==s.total and meta['bits_sha256']==hashlib.sha256(bits).hexdigest(),'Sealed pass')
        check(len(log['stations'])==len(raw['stations'])==len(IDS),'Span count')
        for st,ref in zip(log['stations'],raw['stations']):
            check(all(st[k]==ref[k] for k in ('id','retained','evidence','fit','points','xyz_sha256','measured_sha256'))
                  and st['offset']==ref['offset']+s.total,'Combined provenance')
        s.total+=meta['total']
        s.accepted+=meta['accepted']
        s.sum_sq+=meta['ss']
        for r,b in zip(se.RADII,bits):
            hit=np.unpackbits(b).astype(bool)
            s.best[hit]=np.minimum(s.best[hit],r/1000)
        verified.append(dict(**meta,cache_sha256=sha(saved)))
    check(s.total==scan['points'],'Incomplete combined stage')
    result=dict(mesh_sha256=sha(REF),fixed=s.summary(),verified=verified,run_sha256=sha(out/'run.json'),
                engine=ENGINE,protocol='Identity, seed 42, 1M area samples. Only >100 mm excluded.',
                sample_sha256=hashlib.sha256(s.surface.astype('<f8')).hexdigest())
    if mobile:
        fusion=read(out/'fusion.json')
        summary=read(out/'summary.json')
        mc=out/'mobile.ply'
        indexed=fusion.get('mobile_storage')=='mr130-indexed-v1'
        check(fusion['sha256']['mobile.ply']==summary['files']['mobile.ply']
              and fusion['fixed_points']==scan['points'] and summary['files']['run.json']==result['run_sha256'],
              'Fusion input')
        if indexed:
            check(not mc.exists(),'Ambiguous physical and logical PLY')
        else:
            check(sha(mc)==fusion['sha256']['mobile.ply'],'Mobile digest')
        for b in (indexed_blocks(out,fusion) if indexed else se.blocks(mc)):
            s.update(b)
        check(fusion['merged_points']==summary['points']==s.total and summary['merged_bytes']==len(header(s.total))+12*s.total,
              'Merged count')
        result.update(merged=s.summary(),mobile_sha256=fusion['sha256']['mobile.ply'],
                      export_digest_from_receipt=summary['merged_sha256'])
        result['gain_percentage_points']={
            k:100*(v['hits']-result['fixed']['coverage'][k]['hits'])/result['fixed']['samples']
            for k,v in result['merged']['coverage'].items()}
    result['time']=datetime.now().astimezone().isoformat()
    file=HERE/'history'/(datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'-r08-mjwarp.json')
    with file.open('x') as f:
        json.dump(result,f,indent=2,allow_nan=False)
    print(file,json.dumps(result,indent=2))
    if mobile:
        lines=[]
        for k in ('3mm','100mm'):
            before=result['fixed']['coverage'][k]['percent']
            after=result['merged']['coverage'][k]['percent']
            gain=result['gain_percentage_points'][k]
            lines.append(f'{k} whole object {before:.4f}% fixed to {after:.4f}% combined ({gain:+.4f} pp)')
        print(*lines,sep='\n')
        note=(f"\n\n### {result['time'][:10]} · R08 offline paired verification\n\n"+
              '. '.join(lines)+f". Same one million area samples. [Evidence](analysis/history/{file.name}). "
              "Simulated returns only. This audit creates no new exposures.\n")
        with (HERE.parent/'EXPERIMENTS.md').open('a',encoding='utf8') as log:
            log.write(note)


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('job',type=Path)
    cli.add_argument('cache',type=Path)
    cli.add_argument('--measure',action='store_true')
    cli.add_argument('--mobile',action='store_true')
    cli.add_argument('--timeout',type=int,default=3600)
    a=cli.parse_args()
    if a.measure:
        a.cache.mkdir(exist_ok=True)
        for seq in range(2):
            target=a.cache/f'pass{seq}.npz'
            if not target.exists():
                replay(a.job.resolve()/f'pass{seq}',seq,target,a.timeout)
        wait(a.job/'combined/run.json',time.monotonic()+300)
    finish(a.job,a.cache,a.mobile)
