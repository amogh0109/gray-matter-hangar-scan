"""Independent whole-object R10 assessment. Run only after acquisition closes."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import numpy as np
from .r08_audit import se,check,sha,read,corrected,angles,project,WIRE,HERE
from rebuild.merged_stream import header
from rebuild.r09_store import measured
from .r10_native_reader import blocks


def audit(out,reference):
    fixed=read(out/'fixed/run.json')
    summary=read(out/'summary.json')
    fusion=read(out/'motion/fusion.json')
    check(sha(reference)==fixed['upload_sha256'],'Assessment reference differs from uploaded object')
    check(sha(out/'fixed/run.json')==summary['fixed_sha256'] and
          sha(out/'motion/fusion.json')==summary['fusion_sha256'] and
          sha(out/'motion/motion.json')==summary['motion_sha256'],'Changed closed run receipt')
    scorer=se.Score(reference,workers=1)
    combined=hashlib.sha256(header(fusion['merged_points']))
    fixed_sha=hashlib.sha256(header(fusion['fixed_points']))
    offset=0
    for span in fixed['spans']:
        nd=Path(span.get('calibration_stage',span['stage']))/span['evidence']
        check(sha(nd)==span['fit']['measurement_sha256'] and offset==span['offset'],'Changed fixed span')
        from rebuild.r08_calibration import calibrate
        with np.load(nd,allow_pickle=False) as z:
            np.testing.assert_array_equal(z['origin'],span['fit']['origin'])
            fit=calibrate(z,dict(span,xyz=z['origin'].tolist(),rotation=z['rotation'].tolist()))
            np.testing.assert_allclose(z['origin']+np.asarray(fit['translation_m']),span['xyz'],rtol=0,atol=1e-9)
            np.testing.assert_allclose(np.asarray(fit['rotation_delta'])@z['rotation'],span['rotation'],rtol=0,atol=1e-9)
            a,e=z['full_azimuth'],z['full_elevation']
            check((len(a),len(e))==(80555,32446),'Wrong native grid')
            pitch=2*np.pi/len(a)
            np.testing.assert_allclose(a,np.arange(len(a))*pitch,atol=1e-10,rtol=0)
            np.testing.assert_allclose(e,np.deg2rad(-55)+(np.arange(len(e))+.5)*pitch,atol=1e-10,rtol=0)
            if span['kind']=='window':
                check(z['ranges'].shape==(5028,2025),'Wrong detail calibration grid')
            pose=(z['origin'],z['rotation'],(np.cos(a),np.sin(a),np.cos(e),np.sin(e)))
        for k,v in fit.items():
            np.testing.assert_allclose(v,span['fit'][k],rtol=1e-8,atol=1e-10,err_msg=k)
        wire=hashlib.sha256();cloud=hashlib.sha256();last=-1
        for x in blocks(span,se.BLOCK):
                count=len(x)
                ids=x['index']
                check(len(x)==count and int(ids[0])>last and (ids[1:]>ids[:-1]).all()
                      and ((x['range']>=.4)&(x['range']<=120)).all(),'Invalid native records')
                if span['kind']=='window':
                    c,r=np.divmod(ids,32446)
                    a,b,d,e=span['window']
                    check(((c>=a)&(c<b)&(r>=d)&(r<e)).all(),'Outside measured window')
                last=int(ids[-1])
                wire.update(x)
                p=corrected(project(x,pose),span['fit'])
                cloud.update(p);fixed_sha.update(p);combined.update(p)
                scorer.update(p)
                offset+=len(p)
        check(wire.hexdigest()==span['raw_sha256'] and cloud.hexdigest()==span['xyz_sha256'],'Fixed span digest')
        print('Independently reconstructed',span['kind'],span['id'],offset,flush=True)
    check(offset==fusion['fixed_points'] and fixed_sha.hexdigest()==fusion['sha256']['scan.ply'],'Fixed cloud identity')
    before=scorer.summary()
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
    mobile_header=header(n).replace(b'metres Z up\n',b'metres Z up'+b' '*(12-len(str(n)))+b'\n')
    mobile=hashlib.sha256(mobile_header)
    count=0
    for i,f in enumerate(fusion['frames']):
        check(f==read(out/'motion/mr130'/f'{i:05d}.json') and f['offset']==count and
              f['ray_engine']=='mujoco_warp.rays' and f['ray_device']=='cuda:0','Changed native exposure')
        z,ids=measured(out/'motion',i,f)
        check(not len(ids) or f['accepted'],'Rejected frame points')
        T=np.array(f['estimated_world_T_camera'])
        rows=hashlib.sha256()
        for start in range(0,len(ids),150000):
            ix=ids[start:start+150000];depth=z.ravel()[ix]
            check((depth>0).all(),'Invalid retained depth')
            p=(np.column_stack((slopes[ix]*depth[:,None],depth))@T[:3,:3].T+T[:3,3]).astype('<f4')
            rows.update(p);mobile.update(p);combined.update(p)
            scorer.update(p)
            count+=len(p)
        check(rows.hexdigest()==f['xyz_sha256'],'Wrist frame digest')
    check(count==n and mobile.hexdigest()==fusion['sha256']['mobile.ply']
          and combined.hexdigest()==summary['merged_sha256'] and scorer.total==summary['points'],
          'Combined PLY differs from recorded measurement')
    result=dict(fixed=before,merged=scorer.summary(),run=str(out),reference_sha256=sha(reference),
                sample_sha256=hashlib.sha256(scorer.surface.astype('<f8')).hexdigest(),
                merged_sha256=combined.hexdigest(),time=datetime.now().astimezone().isoformat())
    release='r11' if fixed.get('hardware_profile')=='r11-geb271-v1' else 'r10'
    if release=='r11':result.update(hardware_profile=fixed['hardware_profile'],layout_variant=fixed['layout_variant'],
                                   physical_layout_sha256=fixed['physical_layout_sha256'],
                                   fixed_energy_scenarios=fixed['power_ledger']['energy_scenarios'])
    file=HERE/'history'/(datetime.now().strftime('%Y%m%d-%H%M%S-%f')+f'-{release}.json')
    with file.open('x') as f:
        json.dump(result,f,indent=2,allow_nan=False)
    if release=='r11':
        assessment=out/'assessment.json'
        if not assessment.exists():
            with assessment.open('x',encoding='utf8') as f:
                json.dump(dict(result,scope='Offline post-close assessment only',independent_receipt=file.name,
                               independent_receipt_sha256=sha(file)),f,indent=2,allow_nan=False)
    print(file,json.dumps(result,indent=2))
    with (HERE.parent/'EXPERIMENTS.md').open('a',encoding='utf8') as f:
        f.write(f'\n\n### {release.upper()} independent paired assessment\n\n'
                +'. '.join(f"{k}: {before['coverage'][k]['percent']:.4f}% fixed to "
                    f"{result['merged']['coverage'][k]['percent']:.4f}% merged" for k in ('3mm','100mm'))+
                f". [Receipt](analysis/history/{file.name}).\n")


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('out',type=Path)
    p.add_argument('reference',type=Path)
    a=p.parse_args()
    audit(a.out,a.reference)
