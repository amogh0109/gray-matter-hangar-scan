"""Exact offline incremental union against a separately verified immutable baseline."""
import argparse
import datetime
import hashlib
import math
from pathlib import Path
import json
import time

import numpy as np
from scipy.ndimage import maximum_filter
from scipy.spatial import cKDTree

if __package__:
    from . import stream_eval as se
else:
    import stream_eval as se
from stream_provenance import mobile


def relevant(surface):
    """Conservative spatial culling. Every potentially matching point is retained."""
    if not len(surface):
        return lambda p:p[:0]
    low,high=surface.min(0)-.100001,surface.max(0)+.100001
    size=np.maximum(.100001,(high-low)/160.)
    occupied=np.zeros(tuple(np.ceil((high-low)/size).astype(int)+1),np.uint8)
    occupied[tuple(((surface-low)/size).astype(int).T)]=1
    dilated=maximum_filter(occupied,size=3,mode='constant')
    def select(p):
        for j in np.argsort(high-low):
            v=p[:,j]
            p=p[(v>=low[j])&(v<=high[j])]
            if not len(p):
                return p
        cell=((p-low)/size).astype(int)
        return p[dilated[tuple(cell.T)]!=0]
    return select


def cached_hits(base,src,possible):
    """Use audited offline sample bits only for the exact matching fixed PLY."""
    from stream_union import resolve_cache,load_cache
    file=resolve_cache(base['cache_file'])
    m,bits=load_cache(file)
    se.check(m['role']=='fixed' and m['mesh_sha256']==base['mesh_sha256'] and
             m['sources']==src and m['audit']==base['provenance'] and
             m['cloud_sha256']==base['xyz_sha256'],'Fixed cache provenance mismatch')
    old=np.full(possible.sum(),np.inf)
    for radius,mask in reversed(list(zip(se.RADII,bits))):
        hit=np.unpackbits(mask).astype(bool)
        se.check(hit.sum()==base['fixed']['coverage'][f'{radius}mm']['hits'],
                 'Fixed cache hit mismatch')
        old[hit[possible]]=radius/1000
    return old


def checked_payload(path,expected,hashes):
    """Hash both original file and XYZ bytes in the same bounded sequential pass."""
    file=hashlib.sha256()
    with path.open('rb') as fp:
        n=se.header(fp,path)
        offset=fp.tell()
        fp.seek(0)
        file.update(fp.read(offset))
        for start in range(0,n,se.BLOCK):
            size=12*min(se.BLOCK,n-start)
            data=fp.read(size)
            se.check(len(data)==size,'Truncated cloud')
            file.update(data)
            for h in hashes:
                h.update(data)
        se.check(not fp.read(1),'Untracked cloud bytes')
    se.check(expected==file.hexdigest(),'Cloud file digest mismatch')
    return n


def pair(root,mesh,baseline):
    started=time.perf_counter()
    root,mesh=Path(root).resolve(),Path(mesh).resolve()
    base=se.read_json(baseline)
    fixed=base['fixed']
    fusion=se.read_json(root/'fusion.json')
    scan=root/'scan.ply'
    depth=root/'mobile.ply'
    expected=fusion['sha256']
    se.check(base['mesh_sha256']==se.sha(mesh) and fixed['samples']==se.SAMPLES and
             fixed['seed']==se.SEED and fixed['points']['cutoff_mm']==100 and
             fixed['points']['total']==fusion['fixed_points']==base['provenance']['fixed_reconstructed'],
             'Different evaluation inputs')
    src=[x for x in base['sources'] if x['role']=='fixed']
    se.check(len(src)==1 and src[0]['sha256']==expected['scan.ply'],'Different fixed observation file')
    if 'run_sha256' in base['provenance']:
        se.check(base['provenance']['run_sha256']==se.sha(root/'run.json'),'Different fixed poses')
    se.check(expected['mobile.ply']==se.sha(depth),'Different mobile measurements')
    count,images=mobile(root,[dict(file='mobile.ply')],fusion)
    s=se.Score(mesh)
    for p in se.blocks(depth):
        s.update(p)
    se.check(s.total==count==fusion['mobile_points'],'Mobile length mismatch')
    # Only these sampled locations can change their hit status. We never emit
    # a score for a subregion or for the mobile observations by themselves.
    possible=s.best<=.100
    samples=s.surface[possible]
    new=s.best[possible]
    cached='cache_file' in base
    old=cached_hits(base,src,possible) if cached else np.full(len(samples),np.inf)
    candidate=None if cached else relevant(samples)
    payload=hashlib.sha256()
    n=checked_payload(scan,expected['scan.ply'],[payload] if cached else [])
    for xyz in (() if cached else se.blocks(scan)):
        payload.update(xyz)
        local=candidate(xyz).astype(float)
        if not len(local):
            continue
        distances=s.mesh.squared_distance(s.v,s.f,local)[0]
        se.check(np.isfinite(distances).all() and (distances>=0).all(),'Invalid mesh distance')
        local=local[distances<=.1**2]
        if not len(local):
            continue
        lo,hi=local.min(0)-.100001,local.max(0)+.100001
        idx=np.flatnonzero((old>.003)&((samples>=lo)&(samples<=hi)).all(axis=1))
        if len(idx):
            nearest=cKDTree(local).query(samples[idx],distance_upper_bound=math.nextafter(.1,math.inf))[0]
            old[idx]=np.minimum(old[idx],nearest)
    se.check(n==fixed['points']['total'],'Fixed count')
    if cached:
        se.check(payload.hexdigest()==base['xyz_sha256'],'Fixed payload hash mismatch')
    for xyz in se.blocks(depth):
        payload.update(xyz)
    merged=se.merged_output(root)
    total=hashlib.sha256()
    length=checked_payload(merged,expected['merged.ply'],[total])
    se.check(payload.digest()==total.digest() and n+count==fusion['merged_points']==length,'Wrong merged order')
    coverage,gain={},{}
    for r in se.RADII:
        key=f'{r}mm'
        delta=int(np.count_nonzero((new<=r/1000)&(old>r/1000)))
        hits=fixed['coverage'][key]['hits']+delta
        coverage[key]=dict(hits=hits,percent=100*hits/se.SAMPLES,
                           wilson_95_percent=se.evaluate.wilson_percent(hits,se.SAMPLES))
        gain[key]=dict(additional_hits=delta,percentage_points=delta/10000)
    fp=fixed['points']
    k=fp['accepted']
    ss=((fp['rms_point_to_mesh_mm'] or 0)/1000)**2*k+s.sum_sq
    stats=se.point_stats(n+count,k+s.accepted,ss)
    motion=None
    log=root/'mobile.json'
    if log.exists():
        data=se.read_json(log)
        motion=dict(status=data.get('status'),duration_s=data.get('duration_s'),
                    executed_distance_m=data.get('executed_distance_m'),
                    collisions=data.get('collisions'),hull_stops=data.get('hull_stops'),
                    log_sha256=se.sha(log))
        sweep=data.get('sweep',{})
        trace=sweep.get('trace')
        if trace is not None:
            path=root/'mobile-physics-motion.bin'
            se.check(trace['file']==path.name and trace['format']=='<9dB' and
                     trace['rows']==sweep['intervals']+1 and path.stat().st_size==trace['rows']*73
                     and trace['sha256']==se.sha(path),'Physics trace seal mismatch')
            motion['trace']=dict(rows=trace['rows'],sha256=trace['sha256'])
        if 'support_audit' in data:
            seat=root/'mobile-physics-seating.json'
            motion['support_audit']=dict(data['support_audit'],sha256=se.sha(seat))
            motion['gst_filter']=fusion.get('gst_filter')
    return dict(run=root.name,fixed=fixed,merged=dict(fixed,coverage=coverage,points=stats),
                sha256=expected,baseline=baseline.name,baseline_sha256=se.sha(baseline),
                mesh_sha256=base['mesh_sha256'],xyz_sha256=payload.hexdigest(),gain=gain,
                mobile_point_errors=se.point_stats(count,s.accepted,s.sum_sq),
                protocol=base['protocol'],retention=fusion['retention'],fit=fusion['trajectory_fit'],
                fixed_cache=base.get('cache_file'),motion=motion,
                provenance=dict(fixed_reconstructed=n,verified_by_matching_fixed_sha256=True,
                                fusion_sha256=se.sha(root/'fusion.json'),sensor=fusion['sensor'],
                                mobile_profile=fusion.get('mobile_profile'),
                                depth_noise_profile=fusion.get('depth_noise_profile'),
                                sensor_config_sha256=fusion.get('sensor_config_sha256'),
                                projector_excluded=fusion.get('projector_excluded'),
                                sample_xyz_f64le_sha256=hashlib.sha256(s.surface.astype('<f8',copy=False)).hexdigest(),
                                mobile_reconstructed=count,full_depth_images=images),
                processing_wall_s=round(time.perf_counter()-started,3))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('root','mesh','baseline'):
        parser.add_argument(name,type=Path)
    args=parser.parse_args()
    result=pair(args.root,args.mesh,args.baseline)
    now=datetime.datetime.now().astimezone()
    result['time']=now.isoformat()
    path=Path(__file__).resolve().parent/'history'/(now.strftime('%Y%m%d-%H%M%S-%f-')+
                                                  'dual-increment-'+args.root.name+'.json')
    with path.open('x',encoding='utf8') as f:
        json.dump(result,f,indent=2,allow_nan=False)
    se.check(se.read_json(path)==result,'Snapshot mismatch')
    print(path)
    print(json.dumps(result,indent=2))
