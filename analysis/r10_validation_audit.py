"""Incremental independent score against the already verified adaptive fixed campaign."""
import argparse
import hashlib
import json
from datetime import datetime
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from .r08_audit import score_instance,check,sha,read,corrected,project,WIRE,HERE,se
from rebuild.r09_store import measured
from rebuild.merged_stream import header


def baseline_hits(s,cache,manifest,receipt):
    """Reuse original pass hitsets and independently replay only adaptive hit tests."""
    prior=read(HERE/'history/20261218-011726-198820-r08-mjwarp.json')
    check(prior['sample_sha256']==receipt['sample_sha256'],'Sample receipt mismatch')
    for seq,expected in enumerate(prior['verified']):
        path=cache/f'pass{seq}.npz'
        check(sha(path)==expected['cache_sha256'] and manifest['stages'][seq]['seal']==expected['sha'],
              'Changed fixed pass hitset')
        with np.load(path,allow_pickle=False) as f:
            bits=f['bits']
        check(hashlib.sha256(bits).hexdigest()==expected['bits_sha256'],'Changed cached samples')
        for radius,b in zip(se.RADII,bits):
            hit=np.unpackbits(b).astype(bool)
            s.best[hit]=np.minimum(s.best[hit],radius/1000)
    # Existing independent campaign proves all adaptive records are within
    # the 100 mm filter. Repeat only the two coverage hit tests for them.
    check(receipt['combined']['points']['dropped']==prior['fixed']['points']['dropped'],
          'Campaign contains excluded adaptive records; full assessment needed')
    check(receipt['combined']['points']['total']==manifest['points'],'Campaign count mismatch')
    check(receipt['campaign_sha256']==[d['result_sha256'] for d in manifest['details']]
          and receipt['stage_sha256']==manifest['details'][-1]['result_sha256'],'Campaign chain mismatch')
    for span in manifest['spans']:
        if span['kind']!='window':
            continue
        path=Path(span.get('calibration_stage',span['stage']))/span['evidence']
        check(sha(path)==span['fit']['measurement_sha256'],'Changed measured calibration')
        with np.load(path,allow_pickle=False) as z:
            a,e=z['full_azimuth'],z['full_elevation']
            pose=(z['origin'],z['rotation'],(np.cos(a),np.sin(a),np.cos(e),np.sin(e)))
        raw=hashlib.sha256()
        cloud=hashlib.sha256()
        with Path(span['raw_path']).open('rb') as file:
            for j in range(0,span['points'],se.BLOCK):
                count=min(se.BLOCK,span['points']-j)
                x=np.fromfile(file,WIRE,count=count)
                check(len(x)==count,'Short adaptive native evidence')
                raw.update(x)
                p=corrected(project(x,pose),span['fit'])
                cloud.update(p)
                if not len(p):
                    continue
                lo=p.min(axis=0)-.100001
                hi=p.max(axis=0)+.100001
                ids=np.flatnonzero((s.best>.003)&((s.surface>=lo)&(s.surface<=hi)).all(1))
                if len(ids):
                    d=cKDTree(p,compact_nodes=False,balanced_tree=False,leafsize=32).query(
                        s.surface[ids],distance_upper_bound=np.nextafter(.100,np.inf))[0]
                    s.best[ids]=np.minimum(s.best[ids],d)
        check(raw.hexdigest()==span['raw_sha256'] and cloud.hexdigest()==span['xyz_sha256'],'Changed adaptive records')
    points=receipt['combined']['points']
    s.total=points['total'];s.accepted=points['accepted']
    s.sum_sq=(points['rms_point_to_mesh_mm']/1000)**2*s.accepted
    check(s.summary()['coverage']==receipt['combined']['coverage'],'Campaign hitset differs from recorded score')


def export_surface(s,out,result,expected,dest):
    import igl
    check(all(result[k]==expected[k] for k in ('fixed','merged','fixed_receipt_sha256',
          'fixed_manifest_sha256','mobile_sha256','sample_sha256','run')),'Saved assessment differs')
    check(hashlib.sha256(s.surface).hexdigest()==expected['sample_sha256'],'Reference draws differ')
    records=np.empty(len(s.surface),dtype=[('xyz','<f4',3),('class','<u4')])
    records['xyz']=s.surface
    records['class']=np.where(s.best<=.003,0,np.where(s.best<=.1,1,2))
    counts=np.bincount(records['class'],minlength=3).tolist()
    hits=[expected['merged']['coverage'][k]['hits'] for k in ('3mm','100mm')]
    check([counts[0],counts[0]+counts[1]]==hits,'Coverage class accounting')
    mesh=HERE.parent/'public/models/b787_10.stl'
    v,f=igl.read_triangle_mesh(str(mesh))
    a,b,c=v[f].transpose(1,0,2)
    axis=np.cross(b-a,c-a)
    axis/=np.maximum(np.linalg.norm(axis,axis=1)[:,None],1e-15)
    cdf=np.cumsum(.5*igl.doublearea(v,f))
    rng=np.random.default_rng(42)
    lighting=np.empty((len(records),3),dtype=np.int8)
    for start in range(0,len(records),50000):
        part=records[start:start+50000]
        pick,u,w=rng.random((len(part),3)).T
        idx=np.searchsorted(cdf,pick*cdf[-1],side='right')
        flip=u+w>1;u[flip]=1-u[flip];w[flip]=1-w[flip]
        coords=a[idx]+u[:,None]*(b[idx]-a[idx])+w[:,None]*(c[idx]-a[idx])
        check(np.array_equal(coords.astype('<f4'),part['xyz']),'Lighting sample order')
        lighting[start:start+len(part)]=np.rint(axis[idx]*127)
    meta=dict(run_id=out.name,counts=counts,sample_count=len(records),seed=42,cumulative_hits=hits,
              labels=['Within 3 mm','Over 3 mm through 100 mm','Missed beyond 100 mm'],
              colors=['#22D3B0','#FFB32E','#FF386B'],record_bytes=16,
              role='Offline evaluation surface only. Never use as sensor returns or planner input.',
              sample_sha256=expected['sample_sha256'],fixed_manifest_sha256=expected['fixed_manifest_sha256'],
              mobile_sha256=expected['mobile_sha256'],reference_sha256=sha(mesh),
              sha256=hashlib.sha256(records).hexdigest(),lighting_sha256=hashlib.sha256(lighting).hexdigest())
    dest.mkdir(parents=True,exist_ok=True)
    for name,data in (('surface.bin',records.tobytes()),('lighting.bin',lighting.tobytes()),
                      ('surface.json',json.dumps(meta,indent=2).encode())):
        with (dest/name).open('xb') as file:file.write(data)
    print(dest,json.dumps(meta,indent=2))


def audit(out,cache,receipt_path,hitset=None,surface=None,expected=None):
    manifest=read(out/'fixed/run.json')
    fusion=read(out/'motion/fusion.json')
    receipt=read(receipt_path)
    check(sha(out/'fixed/run.json')==fusion['fixed_manifest_sha256'],'Changed staged fixed identity')
    s=score_instance()
    if hitset is None:
        baseline_hits(s,cache,manifest,receipt)
    else:
        with np.load(hitset,allow_pickle=False) as f:
            meta=json.loads(str(f['metadata']))
            bits=f['bits']
        check(meta['receipt_sha256']==sha(receipt_path) and meta['bits_sha256']==hashlib.sha256(bits).hexdigest()
              and meta['sample_sha256']==receipt['sample_sha256'],'Hitset receipt mismatch')
        for radius,b in zip(se.RADII,bits):
            hit=np.unpackbits(b).astype(bool)
            s.best[hit]=np.minimum(s.best[hit],radius/1000)
        p=receipt['combined']['points']
        s.total=p['total'];s.accepted=p['accepted'];s.sum_sq=(p['rms_point_to_mesh_mm']/1000)**2*s.accepted
        check(s.summary()['coverage']==receipt['combined']['coverage'],'Cached hitset score differs')
    before=s.summary()
    sensor=HERE.parent/'rebuild/r08_mr130.json'
    cal=sensor.with_name(read(sensor)['optics'])
    check(sha(sensor)==fusion['config_sha256'] and sha(cal)==fusion['optics_sha256'],'Camera calibration')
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
    n=fusion['mobile_points']
    padded=header(n).replace(b'metres Z up\n',b'metres Z up'+b' '*(12-len(str(n)))+b'\n')
    cloud=hashlib.sha256(padded)
    offset=0
    for i,frame in enumerate(fusion['frames']):
        check(frame==read(out/'motion/mr130'/f'{i:05d}.json') and frame['offset']==offset and
              frame['ray_engine']=='mujoco_warp.rays' and frame['ray_device']=='cuda:0','Invalid native exposure')
        z,ids=measured(out/'motion',i,frame)
        check(not len(ids) or frame['accepted'],'Rejected frame points')
        T=np.array(frame['estimated_world_T_camera'])
        rows=hashlib.sha256()
        for j in range(0,len(ids),150000):
            ix=ids[j:j+150000]
            depth=z.ravel()[ix]
            check((depth>0).all(),'Invalid measured axial depth')
            p=(np.column_stack((slopes[ix]*depth[:,None],depth))@T[:3,:3].T+T[:3,3]).astype('<f4')
            rows.update(p);cloud.update(p);s.update(p)
            offset+=len(p)
        check(rows.hexdigest()==frame['xyz_sha256'],'Changed measured wrist XYZ')
    check(offset==fusion['mobile_points'] and cloud.hexdigest()==fusion['sha256']['mobile.ply']
          and s.total==fusion['merged_points'],'Changed logical wrist cloud')
    result=dict(fixed=before,merged=s.summary(),fixed_receipt_sha256=sha(receipt_path),
        fixed_manifest_sha256=fusion['fixed_manifest_sha256'],mobile_sha256=cloud.hexdigest(),
        sample_sha256=receipt['sample_sha256'],time=datetime.now().astimezone().isoformat(),run=str(out))
    if surface is not None:
        export_surface(s,out,result,read(expected),surface)
        return
    path=HERE/'history'/(datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'-r10-augmented-validation.json')
    with path.open('x') as f:
        json.dump(result,f,indent=2,allow_nan=False)
    print(path,json.dumps(result,indent=2))
    with (HERE.parent/'EXPERIMENTS.md').open('a',encoding='utf8') as f:
        f.write('\n\n### R10 augmented rover incremental assessment\n\n'
            +'. '.join(f"{k}: {before['coverage'][k]['percent']:.4f}% to {result['merged']['coverage'][k]['percent']:.4f}%"
                       for k in ('3mm','100mm'))+f". [Evidence](analysis/history/{path.name}).\n")


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('out','cache','receipt'):
        p.add_argument(name,type=Path)
    p.add_argument('--hitset',type=Path)
    p.add_argument('--surface',type=Path,help='Regenerate the saved score strictly for offline visualisation')
    p.add_argument('--expected',type=Path,help='Existing immutable score receipt')
    a=p.parse_args()
    if bool(a.surface)!=bool(a.expected):p.error('--surface and --expected must be supplied together')
    audit(a.out,a.cache,a.receipt,a.hitset,a.surface,a.expected)
