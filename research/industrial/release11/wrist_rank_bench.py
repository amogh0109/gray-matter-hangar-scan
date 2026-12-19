"""Measured-only R10 static map/native wrist conditioning replay, CPU only."""
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from scipy.spatial import cKDTree

from rebuild.r08_optical import STRESS, local
from rebuild.r08_registration import Reference
from rebuild.r09_store import measured
from rebuild.r11_pose_rank import point_plane_factors, summarize, rank_candidates


JOB=Path('C:/GrayMatter-runs/r10-augmented-rover-validation')


def digest(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()


def reference():
    fixed=JOB/'fixed'
    receipt=json.loads((fixed/'preparation.json').read_bytes())
    p=fixed/'reference.npy'
    assert digest(p)==receipt['reference_sha256']
    result=Reference.__new__(Reference)
    result.index=np.load(p,mmap_mode='r',allow_pickle=False)
    assert result.index.shape==(receipt['reference_points'],3)
    return result,receipt


def match(frame,index,number,base):
    z,ids=measured(JOB/'motion',number,frame)
    ids=ids[np.linspace(0,len(ids)-1,min(16000,len(ids)),dtype=int)]
    p=local(ids,z.ravel()[ids]).astype(float)
    T=np.array(frame['estimated_world_T_camera'])
    q=p@T[:3,:3].T+T[:3,3]
    dest=index.patch(q,.08)
    tree=cKDTree(dest)
    neighbors=dest[tree.query(dest,k=12)[1]]
    dx=neighbors-neighbors.mean(axis=1,keepdims=True)
    vals,vec=np.linalg.eigh(dx.transpose(0,2,1)@dx/12)
    good=(vals[:,1]>1e-9)&(vals[:,0]<.22*vals[:,1])&(vals[:,2]<.0064)
    dest=dest[good]; n=vec[good,:,0]
    tree=cKDTree(dest)
    d,k=tree.query(q,distance_upper_bound=.035)
    keep=np.isfinite(d)
    # Hold out spatially blocked current native observations, matching the
    # prior R09 split. Correspondences are at the stored *estimated* optical
    # pose, so this is conditional geometry, not a fresh ICP validation.
    held=(np.floor(p/.05).astype(np.int64)@np.array([19,31,7]))%5==0
    train=keep&~held
    test=keep&held
    r=np.einsum('ij,ij->i',q[train]-dest[k[train]],n[k[train]])
    ntrain=n[k[train]]
    scale=float(np.clip(np.median(abs(r))*1.48,.002,.02))
    fac=point_plane_factors(q[train],ntrain,T,base[:2],scale,residual=r)
    normal_eig=np.linalg.eigvalsh(ntrain.T@ntrain/len(ntrain))
    test_r=np.abs(np.einsum('ij,ij->i',q[test]-dest[k[test]],n[k[test]]))
    return fac,dict(frame=number,points=len(ids),matched_train=int(train.sum()),matched_test=int(test.sum()),
                    observed_normals_eigenvalues=normal_eig.tolist(),held_p90_mm=float(np.percentile(test_r,90)*1000),
                    scale_mm=1000*scale,distinct_cells=len(fac.cells))


def run():
    started=time.monotonic()
    index,receipt=reference()
    motion=json.loads((JOB/'motion'/'motion.json').read_bytes())
    fusion=json.loads((JOB/'motion'/'fusion.json').read_bytes())
    assert fusion['fixed_manifest_sha256']==receipt['fixed_sha256']
    assert len(motion['strips'])==1
    base=np.array(motion['strips'][0]['base'])
    # Validated stationary group: accepted view timestamps all in the
    # single measured strip, with a fixed controller estimated base pose.
    tt=np.array([e['t'] for e in motion['estimates']])
    poses=np.array([e['pose'] for e in motion['estimates']])
    frames=fusion['frames']
    j=np.searchsorted(tt,[f['t'] for f in frames],side='right')-1
    assert np.max(np.abs(poses[j]-base))<.001
    # Recover the first recorded base prior by removing the documented
    # independent camera mounting/joint floors from the marginal SE(2)
    # covariance and transporting camera-origin uncertainty to the base.
    f=frames[0]; T=np.array(f['prediction']); raw=np.array(f['prior_covariance'])
    sub=raw[np.ix_([0,1,5],[0,1,5])]
    mount_t=np.hypot(.0001,STRESS['mount_translation_sigma_m'])
    mount_r=np.hypot(.0002,STRESS['mount_rotation_sigma_rad'])
    lever=T[:2,3]-base[:2]
    B=np.array([[1.,0.,lever[1]],[0.,1.,-lever[0]],[0.,0.,1.]])
    prior=B@(sub-np.diag([mount_t**2,mount_t**2,mount_r**2]))@B.T
    np.linalg.cholesky(prior)
    nuisance=[mount_t]*3+[mount_r]*3+[STRESS['scale_sigma']]
    factors=[]; rows=[]
    for i,f in enumerate(frames):
        if not f['accepted']:
            continue
        factor,row=match(f,index,i,base)
        factors.append(factor); rows.append(row)
        row['single']=summarize([factor],prior,nuisance,working_lever_m=3.)
    # Compare actual first observed geometry with additions ranked by
    # greatest marginal information. All are *already visited* safe recorded
    # views, and no retrospective order is claimed to have been executed.
    chosen=[0]; remaining=list(range(1,len(factors))); progression=[]
    while remaining:
        ranked=rank_candidates([factors[i] for i in chosen],[(i,factors[i]) for i in remaining],prior,nuisance,working_lever_m=3.)
        winner=ranked[0]
        if not winner['improves']:
            progression.append(dict(chosen=chosen.copy(),geometry=winner,other_candidate_count=len(ranked)-1,
                                    hold='No remaining recorded view improves conditional information'))
            break
        chosen.append(winner['id']); remaining.remove(winner['id'])
        progression.append(dict(chosen=chosen.copy(),geometry=winner,other_candidate_count=len(ranked)-1))
    shared=summarize(factors,prior,nuisance,working_lever_m=3.)
    independent=summarize(factors,prior,nuisance,working_lever_m=3.,shared_cells=False)
    order=[dict(count=i,geometry=summarize(factors[:i],prior,nuisance,working_lever_m=3.)) for i in range(1,len(factors)+1)]
    return dict(scope='conditional information from actual native pixels + fixed measured map, no pose update or new acquisition',
                fixed_manifest=receipt['fixed_sha256'],reference_sha=receipt['reference_sha256'],
                fusion_sha=digest(JOB/'motion'/'fusion.json'),base_estimate=base.tolist(),base_prior=prior.tolist(),
                optical_sigmas=nuisance,frames=rows,actual_order=order,reordered_progression=progression,
                combined_shared=shared,combined_independent_sensitivity=independent,wall_s=float(time.monotonic()-started))


if __name__=='__main__':
    result=run()
    out=Path('F:/GrayMatter-runs/mobile-energy/gocator-study/wrist-rank-v2.json')
    with out.open('x',encoding='utf8') as f:
        json.dump(result,f,indent=2)
    print(json.dumps(dict(wall_s=result['wall_s'],prior_std=(1000*np.sqrt(np.diag(result['base_prior']))).tolist(),
                          single=[{k:r[k] for k in ('frame','distinct_cells','held_p90_mm','observed_normals_eigenvalues')}|{'pose_std':r['single']['base_std_mm_mrad'],'point_sigma':r['single']['point_worst_std_mm']} for r in result['frames']],
                          shared=result['combined_shared'],independent=result['combined_independent_sensitivity'],
                          reordered=[[r['chosen'],r['geometry']['point_worst_std_mm']] for r in result['reordered_progression']]),indent=2))
