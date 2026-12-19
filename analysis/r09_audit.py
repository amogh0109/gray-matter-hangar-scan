"""Offline paired assessment of newly measured R09 wrist rows only."""
from pathlib import Path
from datetime import datetime
import argparse
import json
import hashlib
import numpy as np

from .r08_strict_audit import score_instance,check,sha,read,se,REF,HERE
from rebuild.r09_store import measured


def audit(fixed,cache,out):
    scorer=score_instance()
    run=read(fixed/'combined/run.json')
    req=read(out/'request.json')
    check(req['fixed_receipt']['fixed_sha256']==sha(fixed/'combined/run.json'),'Fixed receipt mismatch')
    for seq,group in enumerate(run['passes']):
        with np.load(cache/f'pass{seq}.npz',allow_pickle=False) as file:
            meta=json.loads(str(file['metadata']))
            bits=file['bits']
        check(meta['sha']==group['fixed_stage_sha256']==sha(fixed/f'pass{seq}/fixed-stage.json')
              and meta['total']==group['points'] and meta['bits_sha256']==hashlib.sha256(bits).hexdigest(),
              'Fixed evidence differs')
        scorer.total+=meta['total']
        scorer.accepted+=meta['accepted']
        scorer.sum_sq+=meta['ss']
        for radius,b in zip(se.RADII,bits):
            hit=np.unpackbits(b).astype(bool)
            scorer.best[hit]=np.minimum(scorer.best[hit],radius/1000)
    before=scorer.summary()
    fixed_best=scorer.best.copy()
    fixed_state=(scorer.total,scorer.accepted,scorer.sum_sq)
    fusion=read(out/'fusion.json')
    check(fusion['fixed_points']==scorer.total,'Fixed count')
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
    from rebuild.merged_stream import header
    n=fusion['mobile_points']
    mobile_header=header(n).replace(b'metres Z up\n',b'metres Z up'+b' '*(12-len(str(n)))+b'\n')
    total_sha=hashlib.sha256(mobile_header)
    offset=0
    for i,frame in enumerate(fusion['frames']):
        check(frame['offset']==offset and frame==read(out/'mr130'/f'{i:05d}.json'),'Frame order')
        z,ids=measured(out,i,frame)
        check(frame['ray_engine']=='mujoco_warp.rays' and frame['ray_device']=='cuda:0'
              and frame['ray_count']==w*h+frame['receiver_in_range']
              and (len(ids)==0 or frame['accepted']),'Invalid acquisition')
        T=np.array(frame['estimated_world_T_camera'])
        row_sha=hashlib.sha256()
        for j in range(0,len(ids),150000):
            ix=ids[j:j+150000]
            depth=z.ravel()[ix]
            check((depth>0).all(),'Retained nonmeasurement')
            points=(np.column_stack((slopes[ix]*depth[:,None],depth))@T[:3,:3].T+T[:3,3]).astype('<f4')
            row_sha.update(points)
            total_sha.update(points)
            scorer.update(points)
            offset+=len(points)
        check(row_sha.hexdigest()==frame['xyz_sha256'],'Frame XYZ mismatch')
    check(offset==n and scorer.total==fusion['merged_points']
          and total_sha.hexdigest()==fusion['sha256']['mobile.ply'],'Logical mobile cloud mismatch')
    result=dict(fixed=before,merged=scorer.summary(),fixed_sha256=sha(fixed/'combined/run.json'),
               mobile_sha256=total_sha.hexdigest(),sample_sha256=hashlib.sha256(scorer.surface.astype('<f8')).hexdigest(),
               mesh_sha256=sha(REF),run=str(out),time=datetime.now().astimezone().isoformat())
    result['gain_percentage_points']={k:result['merged']['coverage'][k]['percent']-v['percent']
                                      for k,v in before['coverage'].items()}
    # Compare the original R08 prefix with the same number of acquisitions.
    # Read its accepted, original registered pixels without performing a new scan.
    from rebuild.r08_pixels import measured as r08_measured
    archived=read(fixed/'combined/fusion.json')
    prefix=archived['frames'][:len(fusion['frames'])]
    scorer.best[:]=fixed_best
    scorer.total,scorer.accepted,scorer.sum_sq=fixed_state
    for i,frame in enumerate(prefix):
        z,ids=r08_measured(fixed/'combined',i,frame)
        T=np.array(frame['estimated_world_T_camera'])
        h=hashlib.sha256()
        for start in range(0,len(ids),150000):
            ix=ids[start:start+150000]
            depth=z.ravel()[ix]
            points=(np.column_stack((slopes[ix]*depth[:,None],depth))@T[:3,:3].T+T[:3,3]).astype('<f4')
            h.update(points)
            scorer.update(points)
        check(h.hexdigest()==frame['xyz_sha256'],'R08 original registered frame')
    result['r08_prefix']=dict(exposures=len(prefix),accepted=sum(f['accepted'] for f in prefix),
                              summary=scorer.summary())
    dest=HERE/'history'/(datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'-r09.json')
    with dest.open('x') as f:
        json.dump(result,f,indent=2,allow_nan=False)
    print(dest, json.dumps(result,indent=2))
    with (HERE.parent/'EXPERIMENTS.md').open('a',encoding='utf8') as f:
        lines=[f"{k} {before['coverage'][k]['percent']:.4f}% to {result['merged']['coverage'][k]['percent']:.4f}% "
               f"({result['gain_percentage_points'][k]:+.4f} pp)" for k in ('3mm','100mm')]
        f.write('\n\n### '+result['time'][:10]+' · R09 offline paired assessment\n\n'+'. '.join(lines)+
                f". [Receipt](analysis/history/{dest.name}). One million identical area samples.\n")
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('fixed','cache','out'):
        parser.add_argument(name,type=Path)
    a=parser.parse_args()
    audit(a.fixed,a.cache,a.out)
