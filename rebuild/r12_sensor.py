"""R12 measured wrist registration entry point; no live acquisition changes."""
import numpy as np

from .r08_optical import local
from .r08_registration import stable_pixels,inside,apply
from .r08_sensor import recover
from .r09_registration import align,sequence_check
from .r12_registration import (relocalize,register_with_external_anchor,
                                transform_difference,map_update)


def register_depth(image,reference,eyes,margin,raw_camera,raw_base,raw_covariance,*,
                   mode,prediction=None,tracking_covariance=None,previous=None,keyframes=(),
                   external_base=None,external_covariance=None,optical_covariance=None):
    """Choose tracking/reacquisition/external-anchor mode before an exposure.

    A failed held-out check is never retried with another hypothesis on the
    same exposure. The controller may request a fresh independent view.
    Returns (T, gate, native IDs, measured XYZ, stable pixel count).
    """
    raw_camera=np.asarray(raw_camera,float);raw_base=np.asarray(raw_base,float)
    C=np.asarray(raw_covariance,float)
    if (raw_camera.shape!=(4,4) or raw_base.shape!=(3,) or C.shape!=(6,6) or
            not np.isfinite(np.r_[raw_camera.ravel(),raw_base,C.ravel()]).all() or not np.allclose(C,C.T)):
        raise ValueError('Finite measured raw camera/base and symmetric covariance required')
    np.linalg.cholesky(C)
    pixels=stable_pixels(image)
    ids=np.empty(0,'<u4');xyz=np.empty((0,3),'<f4')
    chosen=pixels[::max(1,len(pixels)//45000)]
    source=local(chosen,image.ravel()[chosen])
    if mode=='external':
        T,gate=register_with_external_anchor(source,reference,raw_camera,raw_base,external_base,
                    external_covariance,optical_covariance,eyes,margin,previous)
    elif mode in ('track','relocalize'):
        prediction=np.asarray(prediction,float)
        if mode=='track':
            source=source[inside(apply(source,prediction),eyes,margin)]
            T,gate=align(source,reference,prediction,tracking_covariance)
            gate['method']='R12 local predicted-frame tracking'
        else:
            T,gate=relocalize(source,reference,prediction,raw_camera,C,eyes,margin,keyframes)
        if gate['accepted']:
            check=sequence_check(source,T,previous)
            gate['sequence_check']=check
            delta=transform_difference(T,raw_camera)
            nis=float(delta@np.linalg.solve(C,delta))
            gate['raw_map_innovation_squared']=nis
            if check['status']=='disagreement' or nis>16.812:
                gate.update(accepted=False,reason='R12 independent sequence or measured raw map innovation failed')
            else:
                map_update(raw_base,raw_camera,T,gate)
    else:
        raise ValueError('Unknown preselected registration mode')
    gate.update(registration_mode=mode,raw_map_prior=raw_camera.tolist(),raw_map_prior_covariance=C.tolist())
    if not gate['accepted']:
        return raw_camera,gate,ids,xyz,len(pixels)
    pieces=[]
    for i in range(0,len(pixels),150000):
        tile=pixels[i:i+150000]
        pieces.append(tile[inside(recover(tile,image,T),eyes,margin)])
    ids=np.concatenate(pieces) if pieces else ids
    if not len(ids):
        gate.update(accepted=False,reason='No measured foreground after registration')
        gate.pop('updated_base_estimate',None);gate.pop('updated_base_covariance',None)
        return raw_camera,gate,ids,xyz,len(pixels)
    xyz=np.empty((len(ids),3),'<f4')
    for i in range(0,len(ids),150000):
        tile=slice(i,i+150000);xyz[tile]=recover(ids[tile],image,T)
    return T,gate,ids,xyz,len(pixels)
