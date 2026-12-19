"""Read-only offline overlap with acquisition. Publish only verified full-object scores."""
from pathlib import Path
import argparse
import datetime
import hashlib
import json
import time
import zlib
from contextlib import contextmanager

import numpy as np
if __package__:
    from . import stream_eval as se
else:
    import stream_eval as se
from stream_provenance import station_metadata,native_grid,get
from stream_union import freeze,HERE

WIRE=np.dtype([('index','<u4'),('range','<f4')])
GRID=(80555,32446)
LIMIT=GRID[0]*GRID[1]
# Smaller index ranges localize fixture removals. These are evidence hashes,
# never independent scores or surface regions.
SPLIT=2**23


@contextmanager
def read_shared(path):
    """Allow the Windows acquisition worker to retire its temporary candidate."""
    import os
    if os.name!='nt' or path.suffix!='.candidate':
        with path.open('rb') as f:
            yield f
        return
    import ctypes
    from ctypes import wintypes
    import msvcrt
    create=ctypes.WinDLL('kernel32',use_last_error=True).CreateFileW
    create.argtypes=(wintypes.LPCWSTR,wintypes.DWORD,wintypes.DWORD,wintypes.LPVOID,
                     wintypes.DWORD,wintypes.DWORD,wintypes.HANDLE)
    create.restype=wintypes.HANDLE
    # GENERIC_READ, share read/write/delete, OPEN_EXISTING, normal attributes.
    h=create(str(path),0x80000000,7,None,3,0x80,None)
    if h==wintypes.HANDLE(-1).value:
        raise ctypes.WinError(ctypes.get_last_error())
    with os.fdopen(msvcrt.open_osfhandle(h,os.O_RDONLY|os.O_BINARY),'rb') as f:
        yield f


def angles(path):
    with np.load(path,allow_pickle=False) as nav:
        a,e=nav['full_azimuth'],nav['full_elevation']
        o,r=nav['origin'],nav['rotation']
        step=int(nav['index_stride'])
        pick=slice(step//2,None,step)
        np.testing.assert_array_equal(nav['azimuth'],a[pick])
        np.testing.assert_array_equal(nav['elevation'],e[pick])
        se.check(step==16 and (len(a),len(e))==GRID,'Wrong raster')
        pitch=2*np.pi/len(a)
        np.testing.assert_allclose(a,np.arange(len(a))*pitch,atol=1.e-10,rtol=0)
        np.testing.assert_allclose(e,np.deg2rad(-55)+(np.arange(len(e))+.5)*pitch,atol=1.e-10,rtol=0)
        se.check(np.allclose(r.T@r,np.eye(3),atol=1.e-7) and np.linalg.det(r)>0 and
                 r[2,2]>0 and np.isfinite(o).all(),'Bad fitted pose')
        return o,r,(np.cos(a),np.sin(a),np.cos(e),np.sin(e))


def records(path):
    """Close each read before doing any CPU work. Never block the writer's unlink."""
    n,rest=divmod(path.stat().st_size,8)
    se.check(not rest,'Unsealed records')
    last=-1
    for k in range(0,n,se.BLOCK):
        if path.suffix=='.candidate' and (path.parent/'S14.ranges').exists():
            raise FileNotFoundError('Early read deadline reached')
        count=min(se.BLOCK,n-k)
        with read_shared(path) as fd:
            fd.seek(8*k)
            x=np.fromfile(fd,dtype=WIRE,count=count)
        ix=x['index']
        se.check(len(ix)==count and int(ix[0])>last and int(ix[-1])<LIMIT and
                 np.all(ix[1:]>ix[:-1]),'Invalid ray order')
        last=int(ix[-1])
        d=x['range']
        se.check(np.all((d>=.4)&(d<=120.)),'Invalid range')
        at=0
        while at<len(x):
            key=int(ix[at])//SPLIT
            end=ix.searchsorted((key+1)*SPLIT)
            yield key,x[at:end]
            at=end


def project(x,pose):
    origin,r,(ca,sa,ce,se_)=pose
    i,j=np.divmod(x['index'],GRID[1])
    d=x['range']
    h=d*ce[j]
    xyz=np.column_stack((h*ca[i],h*sa[i],d*se_[j]))
    return (xyz@r.T+origin).astype('<f4')


def compute(score,path,pose,requested=None):
    current=None
    out={}
    def save():
        if current is not None:
            bits=np.stack([np.packbits(score.best<=r/1000) for r in se.RADII])
            out[current]=(raw.hexdigest(),xyz.hexdigest(),score.total,
                          score.accepted,score.sum_sq,zlib.compress(bits,1))
    for key,x in records(path):
        if requested is not None and key not in requested:
            continue
        if key!=current:
            save()
            current=key
            raw,xyz=hashlib.sha256(),hashlib.sha256()
            score.best.fill(np.inf)
            score.total=score.accepted=0
            score.sum_sq=0.
        raw.update(x)
        p=project(x,pose)
        xyz.update(p)
        score.update(p)
    save()
    return out


def process(root,mesh,expected,timeout):
    started=time.perf_counter()
    root=root.resolve()
    mesh_hash=se.sha(mesh)
    score=se.Score(mesh)
    cache={}
    hashes={}
    receipts=set()
    while not (root/'fixed-stage.json').is_file():
        se.check(time.perf_counter()-started<timeout,'Waiting for fixed stage timed out')
        pending=[p for p in sorted((root/'station-receipts').glob('S*.json'))
                 if p.stem not in receipts]
        if pending:
            receipt=pending[0]
            key=receipt.stem
            meta=se.read_json(receipt)
            nav=root/'evidence'/(key+'.npz')
            data=nav.with_suffix('.bin')
            digest=se.sha(nav)
            se.check(meta['sha256']['evidence/'+nav.name]==digest and
                     meta['points']*8==data.stat().st_size,'Bad receipt')
            old=cache.get(key,{}) if hashes.get(key)==digest else {}
            raw={}
            wire=hashlib.sha256()
            for block,x in records(data):
                wire.update(x)
                raw.setdefault(block,hashlib.sha256()).update(x)
            se.check(wire.hexdigest()==meta['sha256']['evidence/'+data.name],'Bad station digest')
            redo={b for b,h in raw.items() if b not in old or h.hexdigest()!=old[b][0]}
            if redo:
                old.update(compute(score,data,angles(nav),redo))
            cache[key]=old
            hashes[key]=digest
            receipts.add(key)
            print(datetime.datetime.now(),key,'receipt checked, recomputed blocks',len(redo),flush=True)
            continue
        if any((root/'.measured').glob('S14.*')) or (root/'acquired.json').is_file():
            time.sleep(1)
            continue
        ready=[p for p in sorted((root/'.measured').glob('S*.candidate'))
               if p.stem not in cache and not p.with_suffix('.ranges').exists()]
        if not ready or len(cache)>=expected-1:
            time.sleep(2)
            continue
        path=ready[0]
        key=path.stem
        nav=root/'evidence'/(key+'.npz')
        hashes[key]=se.sha(nav)
        t=time.perf_counter()
        try:
            cache[key]=compute(score,path,angles(nav))
        except FileNotFoundError:
            # Finalization retired the candidate. Only use sealed evidence now.
            print('Retired',key,flush=True)
            continue
        print(datetime.datetime.now(),key,'preprocessed',sum(v[2] for v in cache[key].values()),
              'records in',round(time.perf_counter()-t,3),'s',flush=True)
    return finish(root,mesh,mesh_hash,score,started,expected,hashes,cache)


def finish(root,mesh,mesh_hash,score,started,expected,hashes,cache):
    sealed=time.perf_counter()
    run=se.read_json(root/'run.json')
    seal=se.read_json(root/'fixed-stage.json')
    ids=station_metadata(run)
    se.check(len(ids)==expected and run['model']=='Leica ScanStation P40','Unexpected trial')
    native_grid(root,run)
    masks=np.zeros((2,se.SAMPLES//8),dtype=np.uint8)
    n=k=precomputed=0
    ss=0.
    payload=hashlib.sha256()
    filehash=hashlib.sha256()
    navhash={}
    evidencehash={}
    ply=root/'scan.ply'
    with ply.open('rb') as stream:
        size=se.header(stream,ply)
        off=stream.tell()
        stream.seek(0)
        filehash.update(stream.read(off))
        for station in run['stations']:
            key=f"S{station['id']:02}"
            se.check(station['offset']==n,'Offset mismatch')
            receipt=root/'station-receipts'/(key+'.json')
            if receipt.exists():
                rec=se.read_json(receipt)
                se.check(all(rec[name]==station[name] for name in ('id','offset','points')) and
                         all(seal['sha256'][p]==d for p,d in rec['sha256'].items()),'Receipt mismatch')
            nav=get(root,station['evidence'])
            digest=se.sha(nav)
            navhash[station['evidence']]=digest
            pose=angles(nav)
            np.testing.assert_array_equal(pose[0],station['xyz'])
            np.testing.assert_array_equal(pose[1],station['rotation'])
            data=get(root,station['retained'])
            raw={}
            wirehash=hashlib.sha256()
            for block,x in records(data):
                wirehash.update(x)
                raw.setdefault(block,hashlib.sha256()).update(x)
            evidencehash[station['retained']]=wirehash.hexdigest()
            old=cache.pop(key,{}) if hashes.get(key)==digest else {}
            redo={b for b,h in raw.items() if b not in old or h.hexdigest()!=old[b][0]}
            if redo:
                old.update(compute(score,data,pose,redo))
            start=n
            for b,h in raw.items():
                rh,xh,count,accepted,sq,bits=old[b]
                se.check(h.hexdigest()==rh,'Evidence changed during scoring')
                projected=hashlib.sha256()
                for i in range(0,count,se.BLOCK):
                    nb=12*min(se.BLOCK,count-i)
                    xyz=stream.read(nb)
                    se.check(len(xyz)==nb,'Truncated fixed PLY')
                    projected.update(xyz)
                    payload.update(xyz)
                    filehash.update(xyz)
                se.check(projected.hexdigest()==xh,'Reconstructed XYZ differs from PLY')
                masks|=np.frombuffer(zlib.decompress(bits),dtype=np.uint8).reshape(masks.shape)
                n+=count
                k+=accepted
                ss+=sq
                if b not in redo:
                    precomputed+=count
            se.check(n-start==station['points'],'Wrong station count')
            print(datetime.datetime.now(),key,'verified',n-start,'redo blocks',len(redo),flush=True)
        se.check(n==run['points']==size and not stream.read(1),'Incomplete payload')
    se.check(mesh_hash==se.sha(mesh),'Mesh changed')
    score.total,score.accepted,score.sum_sq=n,k,ss
    score.best.fill(np.inf)
    for r,bits in reversed(list(zip(se.RADII,masks))):
        score.best[np.unpackbits(bits).astype(bool)]=r/1000
    records_out=[dict(role='fixed',file='scan.ply',points=n,sha256=filehash.hexdigest())]
    audit=dict(fixed_reconstructed=n,mobile_reconstructed=0,full_depth_images=0,
        profile=run['profile'],installed_ids=ids,layout=run['layout'],sequence=run.get('sequence',0),
        grid=list(GRID),model=run['model'],station_files_sha256=navhash,
        retained_files_sha256=evidencehash,run_sha256=se.sha(root/'run.json'),
        acquisition=run['acquisition'],precomputed_verified=precomputed,
        ray_index_block=SPLIT,collisions=run['collisions'])
    digests={'scan.ply':filehash.hexdigest(),'run.json':audit['run_sha256'],
             'evidence/mobile_support.npz':se.sha(root/'evidence/mobile_support.npz'),
             **navhash,**evidencehash}
    if run['acquisition'].get('support_check')=='physics-seating.json':
        seat_file=root/'physics-seating.json'
        seats=se.read_json(seat_file)
        digests[seat_file.name]=se.sha(seat_file)
        audit['support_audit']=dict(file=seat_file.name,sha256=digests[seat_file.name],
            verified=seats['verified'],planned_count=len(seats['planned_seating']),
            raw_count=len(seats['raw_events']),collisions=seats['collisions'])
    se.check(seal['profile']==run['profile'] and seal['sha256']==digests,
             'Station or PLY seal mismatch')
    audit['seal_sha256']=se.sha(root/'fixed-stage.json')
    cachefile=freeze(score,root,mesh_hash,payload.hexdigest(),records_out,'fixed',audit)
    return dict(run=root.name,mesh_sha256=mesh_hash,sources=records_out,block_size=se.BLOCK,
        fixed=score.summary(),xyz_sha256=payload.hexdigest(),provenance=audit,cache_file=cachefile.name,
        protocol='World metres, identity, seed 42, 1M full area. Exclude >100 mm. '
                 'Inclusive 3 and 100 mm nearest accepted point. Exact verified block unions.',
        processing_wall_s=round(time.perf_counter()-started,3),
        after_seal_wall_s=round(time.perf_counter()-sealed,3))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path)
    p.add_argument('mesh',type=Path)
    p.add_argument('--heads',type=int,default=16)
    p.add_argument('--timeout',type=int,default=2400)
    args=p.parse_args()
    result=process(args.root,args.mesh,args.heads,args.timeout)
    now=datetime.datetime.now().astimezone()
    result['time']=now.isoformat()
    dest=HERE/'history'/(now.strftime('%Y%m%d-%H%M%S-%f-')+'dual-pipeline-'+args.root.name+'.json')
    with dest.open('x',encoding='utf8') as f:
        json.dump(result,f,indent=2,allow_nan=False)
    se.check(se.read_json(dest)==result,'Snapshot error')
    print(dest)
    print(json.dumps(result['fixed'],indent=2))
