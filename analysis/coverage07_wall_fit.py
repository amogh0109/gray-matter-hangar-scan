"""Experimental range calibration using measured navigation rays and known walls only.
No access to the reference object, simulator states, evaluator or scores.
"""
from pathlib import Path
import argparse
import hashlib
import time
import json
import numpy as np
from scipy.spatial.transform import Rotation


def transform(points,model):
    if not model['accepted']:
        return points
    origin=np.array(model['origin'])
    rel=points-origin
    radius=np.linalg.norm(rel,axis=1)
    if np.any(radius<=0):
        raise ValueError('Nonpositive range')
    factor=(1+model['offset_m']/radius)/(1+model['scale_ppm']*1e-6)
    return np.ascontiguousarray((rel*factor[:,None])@np.array(model['rotation_delta']).T+
                                origin+model['translation_m'],dtype='<f4')


def calibrate(z,station):
    t=z['origin']
    R=z['rotation']
    np.testing.assert_array_equal(station['xyz'],t)
    np.testing.assert_array_equal(station['rotation'],R)
    ranges=z['ranges']
    # Interleaved acquisition sectors for validation, reserved before solving.
    idx=np.random.default_rng(571).choice(ranges.size,400000,replace=False)
    idx=idx[np.isfinite(ranges.ravel()[idx])]
    i,j=np.divmod(idx,ranges.shape[1])
    a,e=z['azimuth'][i],z['elevation'][j]
    unit=np.column_stack((np.cos(a)*np.cos(e),np.sin(a)*np.cos(e),np.sin(e)))@R.T
    distance=ranges.ravel()[idx].astype(float)
    local=unit*distance[:,None]
    p=t+local
    diff=np.column_stack((p[:,0]-40*np.sign(p[:,0]),p[:,1]-36*np.sign(p[:,1]),p[:,2]))
    axis=np.argmin(abs(diff),axis=1)
    rows=np.arange(len(p))
    residual=diff[rows,axis]
    incidence=unit[rows,axis]
    good=(abs(residual)<.015)&(abs(incidence)>.15)
    test=good&((i//32)%5==0)
    train=good&~test
    normal=np.eye(3)[axis]
    # Linearized point-to-plane fit in metres. Separate rigid, offset and scale
    # degrees of freedom. Use one m of angle lever per 30 m and ppm units rescaled.
    J=np.column_stack((normal,np.cross(local,normal)/30,incidence,-distance*incidence/50))
    A,b=J[train],residual[train]
    sigma=np.hypot(.00045*incidence[train],
                   distance[train]*np.sqrt(1-incidence[train]**2)*np.deg2rad(8/3600))
    x=np.zeros(8)
    for k in range(7):
        err=b+A@x
        weight=1/(sigma*np.sqrt(1+(err/(2*sigma))**2)**.5)
        x,_,rank,s=np.linalg.lstsq(A*weight[:,None],-b*weight,rcond=None)
        if rank!=8:
            raise ValueError('Unobservable range or pose fit')
    delta=Rotation.from_rotvec(x[3:6]/30).as_matrix()
    model=dict(origin=t.tolist(),translation_m=x[:3].tolist(),rotation_delta=delta.tolist(),
               offset_m=float(x[6]),scale_ppm=float(x[7]*20000),accepted=True,
               condition=float(s[0]/s[-1]),train=int(train.sum()),holdout=int(test.sum()))
    q=transform(p[test],model)
    after=residual[test]+np.sum(normal[test]*(q-p[test]),axis=1)
    def stats(d):
        return [float(v) for v in np.quantile(abs(d)*1000,[.5,.9,.99])]
    before=stats(residual[test])
    new=stats(after)
    model.update(holdout_abs_mm_before=before,holdout_abs_mm_after=new)
    # Fixed eligibility gates use independent building observations only.
    model['accepted']=bool(model['holdout']>=5000 and model['condition']<200 and
        np.linalg.norm(x[:3])<.012 and np.linalg.norm(x[3:6])/30<.0003 and
        abs(model['offset_m'])<.006 and abs(model['scale_ppm'])<50 and
        new[0]<before[0] and new[1]<=before[1])
    return model


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('run',type=Path)
    cli.add_argument('output',type=Path)
    args=cli.parse_args()
    start=time.monotonic()
    source=(args.run/'run.json').read_bytes()
    fit=dict(manifest=hashlib.sha256(source).hexdigest(),models={})
    for station in json.loads(source)['stations']:
        sid=station['id']
        path=args.run/'evidence'/f'S{sid:02}.npz'
        with np.load(path,allow_pickle=False) as z:
            model=calibrate(z,station)
        with path.open('rb') as stream:
            model['measurement_sha256']=hashlib.file_digest(stream,'sha256').hexdigest()
        fit['models'][str(sid)]=model
        print(sid,model['accepted'],round(model['offset_m']*1000,3),round(model['scale_ppm'],3),
              round(model['holdout_abs_mm_before'][0],3),round(model['holdout_abs_mm_after'][0],3),flush=True)
    fit['elapsed_s']=time.monotonic()-start
    with args.output.open('x') as f:
        json.dump(fit,f,indent=2)
