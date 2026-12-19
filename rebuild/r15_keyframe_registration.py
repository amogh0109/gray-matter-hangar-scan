"""Measured relative keyframe seeds for independent R12 absolute map gates."""
import numpy as np
from .r12_registration import coarse_fit,split,transform_difference,independent_support
from .r09_registration import sequence_check
from .r12_sensor import register_depth as original
from .r08_registration import stable_pixels,inside
from .r08_optical import local
from .r09_registration import apply


class KeyframeReference:
    def __init__(self,measured):
        self.points=np.asarray(measured[2],float)

    def patch(self,world,radius):
        low=world.min(0)-radius;high=world.max(0)+radius
        return self.points[((self.points>=low)&(self.points<=high)).all(1)]


def train_seed(source,prediction,raw_camera,raw_covariance,eyes,margin,keyframes):
    """Select only training geometry. No current holdout read or map update."""
    train=source[~split(source)]
    if len(train)<256:return prediction,None,[]
    train=train[np.linspace(0,len(train)-1,min(len(train),1800),dtype=int)]
    covariance=np.asarray(raw_covariance,float)
    radius=min(1.5,max(.15,3*np.sqrt(np.linalg.eigvalsh(covariance[:2,:2])[-1])))
    candidates=[];logs=[]
    for i,keyframe in enumerate(keyframes):
        fit=coarse_fit(train,KeyframeReference(keyframe),prediction,eyes,margin,radius)
        if fit is None:
            logs.append(dict(keyframe=i,status='insufficient identifiable training overlap'));continue
        d=transform_difference(fit['T'],raw_camera);nis=float(d@np.linalg.solve(covariance,d))
        witness=independent_support(train,fit['T'],[keyframe])
        eligible=nis<=16.812 and witness is not None
        logs.append(dict(keyframe=i,status='eligible' if eligible else 'raw innovation or measured support failed',
                         raw_nis=nis,training_merit=fit['merit'],training_overlap=fit['overlap'],planar_std=fit['planar_std']))
        if eligible:candidates.append((witness[0],i,fit['T']))
    if not candidates:return prediction,None,logs
    merit,i,T=min(candidates,key=lambda r:(r[0],r[1]))
    for other,j,q in candidates:
        if j==i or other>merit*1.1:continue
        d=transform_difference(q,T)
        if np.linalg.norm(d[:3])>.04 or np.linalg.norm(d[3:])>.025:
            return prediction,None,logs
    return T,i,logs


def register_depth(image,reference,eyes,margin,raw_camera,raw_base,raw_covariance,*,mode,
                   prediction=None,tracking_covariance=None,previous=None,keyframes=(),
                   external_base=None,external_covariance=None,optical_covariance=None):
    """R15 opt-in recovery only. The original map/holdout/raw NIS gates stay."""
    selected=None;logs=[];seed=prediction
    if mode=='relocalize' and keyframes:
        pixels=stable_pixels(image);p=pixels[::max(1,len(pixels)//45000)]
        source=local(p,image.ravel()[p]);seed,selected,logs=train_seed(source,np.asarray(prediction,float),
                          np.asarray(raw_camera,float),np.asarray(raw_covariance,float),eyes,margin,keyframes)
    result=original(image,reference,eyes,margin,raw_camera,raw_base,raw_covariance,mode=mode,
                    prediction=seed,tracking_covariance=tracking_covariance,previous=previous,keyframes=keyframes,
                    external_base=external_base,external_covariance=external_covariance,optical_covariance=optical_covariance)
    if mode!='relocalize':return result
    T,gate,ids,xyz,stable=result
    gate.update(r15_keyframe_training=logs,r15_seed_keyframe=selected)
    if selected is not None and gate['accepted']:
        check=sequence_check(source,T,keyframes[selected]);gate['r15_independent_keyframe_holdout']=check
        if check['status']!='consistent':
            gate.update(accepted=False,reason='R15 selected independent keyframe holdout failed')
            gate.pop('updated_base_estimate',None);gate.pop('updated_base_covariance',None)
            return raw_camera,gate,np.empty(0,'<u4'),np.empty((0,3),'<f4'),stable
    return T,gate,ids,xyz,stable
