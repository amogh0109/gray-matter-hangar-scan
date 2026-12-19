"""Read-only preinstallation design study using measured XYZ and known hangar."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt

from rebuild.engine_contacts import contacts
from rebuild.engine_scene import HANGAR,Rays,model_from_meshes,rig,stl_bytes
from rebuild.r08_fixed import header
from rebuild.r09_plan import keys
from rebuild.scene_layout import stations
from research.industrial import p40_gst,p40_gst_checks

JOB=Path('D:/GrayMatter-runs/mjwarp08')
SAMPLE=Path('F:/GrayMatter-runs/solution-lab-r08/gpu-single-20261218/scan.ply')
PREPARED=Path('F:/GrayMatter-runs/solution-lab-r09-prepared/preparation.json')
LAYOUT='trial-p40-gst-r08'
THETA=2*np.pi/80555
CELLS=.4


def measured_normals(xyz,sample):
    # Estimate normals inside measured voxels, without surfaces interpolated
    # across missing cells. An ambiguous/linear patch gets no incidence credit.
    cell=keys(xyz,CELLS)
    order=np.argsort(cell)
    n=len(xyz)
    count=np.zeros(n)
    sums=np.zeros((n,3))
    moment=np.zeros((n,3,3))
    for j in range(0,len(sample),350000):
        p=np.asarray(sample[j:j+350000])
        k=keys(p,CELLS)
        pos=np.searchsorted(cell[order],k).clip(0,n-1)
        keep=cell[order[pos]]==k
        i=order[pos[keep]]
        local=p[keep]-xyz[i]
        count+=np.bincount(i,minlength=n)
        for a in range(3):
            sums[:,a]+=np.bincount(i,local[:,a],minlength=n)
            for b in range(a,3):
                moment[:,a,b]+=np.bincount(i,local[:,a]*local[:,b],minlength=n)
    for a in range(3):
        for b in range(a):
            moment[:,a,b]=moment[:,b,a]
    denominator=np.maximum(count,1)
    mean=sums/denominator[:,None]
    covariance=moment/denominator[:,None,None]-mean[:,:,None]*mean[:,None,:]
    value,basis=np.linalg.eigh(covariance)
    valid=(count>=6)&(value[:,1]>1.e-5)&(value[:,0]<.20*value[:,1])
    return basis[:,:,0],valid,count


def directions(xyz,eye,normals):
    delta=eye-xyz
    distance=np.linalg.norm(delta,axis=1)
    unit=delta/np.maximum(distance[:,None],1.e-8)
    cosine=np.sum(normals*unit,axis=1)
    fov=(distance>=.4)&(distance<=120.)&(-unit[:,2]>=-np.sin(np.deg2rad(55.)))
    pitch=THETA*distance/np.maximum(abs(cosine),.15)
    return unit,distance,cosine,fov,pitch


def proposals(layout,index):
    free=distance_transform_edt(index['clear']&~index['occupied'])*.2
    for s in layout:
        sid=s['id']
        x,y,z=s['xyz']
        end=abs(x)>37
        axis=0 if end else 1
        along=1-axis
        origin=np.array([x,y,z])
        if z<2:
            # Move inward from the same wall while maintaining measured
            # positive free support for a fixed tripod reservation.
            for depth in (2.4,5.2,8.):
                for offset in (0.,-4.,4.):
                    p=origin.copy()
                    p[axis]-=np.sign(p[axis])*depth
                    p[along]+=offset
                    cell=np.rint((p[:2]+[40,36])/.2).astype(int)
                    if (cell>=0).all() and (cell<free.shape).all() and free[tuple(cell)]>=.85:
                        # Leave rover's nominal launch and adjacent reserve.
                        if np.linalg.norm(p[:2]-[-36.,0.])<2.5:
                            continue
                        yield sid,p,float(free[tuple(cell)])
        else:
            for height in (7.65,13.65):
                for offset in (0.,-6.,6.):
                    if height==z and not offset:
                        continue
                    p=origin.copy()
                    p[2]=height
                    p[along]+=offset
                    if abs(p[along])<((34 if end else 38)):
                        yield sid,p,None


def angular_depth(xyz,eye):
    # A measured endpoint raster provides an occlusion veto, not free-space
    # certification. A missing angular bin gives no predicted sightline.
    a=xyz-eye
    r=np.linalg.norm(a,axis=1)
    phi=np.arctan2(a[:,1],a[:,0])
    el=np.arcsin(a[:,2]/np.maximum(r,1.e-8))
    az=np.floor((phi+np.pi)*(1440/(2*np.pi))).astype(int)%1440
    elev=np.floor((el+np.pi/2)*(720/np.pi)).astype(int).clip(0,719)
    return az*720+elev,r


def predicted_visible(xyz,display,eye,rays,exclude):
    q,d=angular_depth(display,eye)
    depth=np.full(1440*720,np.inf)
    np.minimum.at(depth,q,d)
    q,distance=angular_depth(xyz,eye)
    # Allow voxel extent and range variation, but retain a positive
    # measured angular-neighborhood return as prerequisite.
    measured=np.isfinite(depth[q])&(distance<=depth[q]+.6)
    ids=np.flatnonzero(measured)
    actual=np.zeros(len(xyz),bool)
    if len(ids):
        unit=(xyz[ids]-eye)/distance[ids,None]
        before=rays.trace(eye,unit,exclude=exclude)
        actual[ids]=(before<0)|(before>=distance[ids]-.03)
    return actual


def score_candidate(sid,p,index,normal,valid,baseline,known,cosines,eyes,visibility=None):
    x=index['xyz']
    j=eyes.index(sid)
    unit,distance,cosine,fov,pitch=directions(x,p,normal)
    keep=np.ones(len(eyes),bool)
    keep[j]=False
    # Known original measurements use the actual source bit, even when a
    # new camera's modeled visibility heuristic would disagree.
    retained=np.min(np.where(known[:,keep],baseline[:,keep],np.inf),axis=1)
    original=np.min(np.where(known,baseline,np.inf),axis=1)
    side=(cosine[:,None]*cosines[:,keep]>0)&known[:,keep]
    # Single-source rows can still be considered from their original side.
    side=side.any(1)|((cosine*cosines[:,j]>0)&known[:,j])
    candidate=valid&fov&side
    if visibility is not None:
        candidate &= visibility
    improved=np.minimum(retained,np.where(candidate,pitch,np.inf))
    orig_cap=np.minimum(original,.025)
    next_cap=np.minimum(improved,.025)
    objective=float(np.log(orig_cap[valid]/next_cap[valid]).sum())
    unique=known[:,j]&(known.sum(1)==1)
    drop=known[:,j]&(known.sum(1)==2)
    return dict(station=sid,xyz=p.tolist(),estimated_quality_objective=objective,
                actual_unique_source_rows_at_risk=int(unique.sum()),
                actual_two_to_one_source_rows=int(drop.sum()),
                nominal_projected_candidates=int(candidate.sum()),
                unique_rows_without_predicted_reobservation=int((unique&~candidate).sum()),
                nominal_pitch_improved=int(np.count_nonzero(valid&(improved<original-.00025))),
                nominal_pitch_worse=int(np.count_nonzero(valid&(improved>original+.00025))),
                useful_3mm_pitch_crossings=int(np.count_nonzero(valid&(original>.003)&(improved<=.003))),
                lost_3mm_pitch_crossings=int(np.count_nonzero(valid&(original<=.003)&(improved>.003))),
                median_candidate_range_m=float(np.median(distance[candidate])) if candidate.any() else None,
                median_candidate_incidence_deg=float(np.median(np.rad2deg(np.arccos(abs(cosine[candidate]).clip(0.,1.))))) if candidate.any() else None,
                median_candidate_stretched_pitch_mm=float(np.median(pitch[candidate])*1000) if candidate.any() else None,
                overlapping_other_actual_sources=int(np.count_nonzero(candidate&(known[:,keep].any(1)))))


def installation_check(layout,sid,p):
    changed=[dict(s,xyz=p.tolist()) if s['id']==sid else s for s in layout]
    model=model_from_meshes({'hangar':stl_bytes(HANGAR)},p40_gst.mjcf_parts(rig(changed,42017)))
    audit=p40_gst_checks.inspect_seating(model,contacts(model))
    return dict(verified=audit['verified'],seats=len(audit['planned_seating']),
                unexpected_contacts=audit['collisions'])


def detailed_comparison(row,index,normal,valid,known,current,eyes,rays,model,sample):
    sid,p=row['station'],np.array(row['xyz'])
    j=eyes.index(sid)
    unit,distance,cosine,fov,pitch=directions(index['xyz'],p,normal)
    retained=np.ones(len(eyes),bool)
    retained[j]=False
    oldcos=np.column_stack([v[2] for v in current])
    side=((cosine[:,None]*oldcos)>0)&known
    predicted=valid&fov&side.any(1)&predicted_visible(
        index['xyz'],index['display'],p,rays,model.body(f'S{sid:02d}').id)
    same_source=predicted&known[:,j]
    earlier=current[j]
    values=dict(same_relocated_source_overlap_rows=int(same_source.sum()))
    if same_source.any():
        for name,a,b in [('range_m',earlier[1],distance),
                         ('incidence_deg',np.rad2deg(np.arccos(abs(earlier[2]).clip(0.,1.))),
                          np.rad2deg(np.arccos(abs(cosine).clip(0.,1.)))),
                         ('stretched_pitch_mm',earlier[4]*1000,pitch*1000)]:
            values[f'same_rows_old_{name}_median']=float(np.median(a[same_source]))
            values[f'same_rows_new_{name}_median']=float(np.median(b[same_source]))
    dot=np.column_stack([np.sum(unit*v[0],axis=1) for v in current])
    distinct=np.max(np.where(known[:,retained],dot[:,retained],-1.),axis=1)<=np.cos(np.deg2rad(30.))
    values['projected_rows_with_30deg_from_all_retained_supports']=int(np.count_nonzero(
        predicted&known[:,retained].any(1)&distinct))
    # Checked footprint is centered on the candidate, with 0.65 m square
    # reservation and mounted height. Count only actual measured endpoints.
    hits=0
    floor=p[2]-1.65
    low=np.r_[p[:2]-.65,floor+.015]
    high=np.r_[p[:2]+.65,floor+1.80]
    for start in range(0,len(sample),350000):
        block=sample[start:start+350000]
        hits+=int(np.count_nonzero(((block>=low)&(block<=high)).all(1)))
    values['measured_sample_endpoints_within_mount_reservation']=hits
    return values


def main(screen_receipt=None):
    layout=stations(LAYOUT)
    run=json.loads((JOB/'combined/run.json').read_bytes())
    source_receipt=json.loads(PREPARED.read_bytes())
    for path,key in ((JOB/'combined/run.json','fixed_sha256'),(JOB/'mission.npz','map_sha256'),
                     (SAMPLE,'sample_sha256')):
        with path.open('rb') as f:
            if hashlib.file_digest(f,'sha256').hexdigest()!=source_receipt[key]:
                raise ValueError('Measured input digest changed: '+str(path))
    with np.load(JOB/'mission.npz',allow_pickle=False) as f:
        index=dict(f)
    sample_count=source_receipt['sample_count']
    stride=source_receipt['stride']
    if sample_count!=(run['points']+stride-1)//stride:
        raise ValueError('Sample stride and fixed count mismatch')
    with SAMPLE.open('rb') as f:
        assert f.read(len(header(sample_count)))==header(sample_count)
    sample=np.memmap(SAMPLE,'<f4','r',offset=len(header(sample_count)),shape=(sample_count,3))
    xyz=index['xyz']
    normal,valid,count=measured_normals(xyz,sample)
    eyes=[s['id'] for s in run['stations']]
    known=np.column_stack([(index['sources']&(1<<(sid-1)))!=0 for sid in eyes])
    current=[directions(xyz,np.array(s['xyz']),normal) for s in run['stations']]
    cosines=np.column_stack([v[2] for v in current])
    baseline=np.column_stack([v[4] for v in current])
    model=model_from_meshes({'hangar':stl_bytes(HANGAR)},p40_gst.mjcf_parts(rig(layout,42017)))
    rays=Rays(model)
    if screen_receipt:
        initial=json.loads(Path(screen_receipt).read_text(encoding='utf-8-sig'))
        if initial['measured_rows']!=len(xyz) or initial['normals_supported']!=valid.sum():
            raise ValueError('Measured input changed since initial screen')
        coarse_count=initial['coarse_candidates']
        refined=initial['refined']
    else:
        coarse=[]
        for sid,p,safety in proposals(layout,index):
            r=score_candidate(sid,p,index,normal,valid,baseline,known,cosines,eyes)
            r['measured_floor_clearance_m']=safety
            coarse.append(r)
        coarse_count=len(coarse)
        # Refine the best optimistic contenders for each actual source.
        refined=[]
        for sid in eyes:
            options=sorted([r for r in coarse if r['station']==sid],
                           key=lambda r:-r['estimated_quality_objective'])[:3]
            for r in options:
                p=np.array(r['xyz'])
                visible=predicted_visible(xyz,index['display'],p,rays,model.body(f'S{sid:02d}').id)
                measured=score_candidate(sid,p,index,normal,valid,baseline,known,cosines,eyes,visible)
                measured['measured_floor_clearance_m']=r['measured_floor_clearance_m']
                refined.append(measured)
    # Preinstallation checks for the strongest qualified candidates.
    selected=[]
    for r in sorted(refined,key=lambda a:-a['estimated_quality_objective']):
        if any(o['station']==r['station'] for o in selected):
            continue
        # Research risk preference after the prior S02/S04 regression:
        # retain heads with more than 15 unique measured coarse cells for
        # the first one-at-a-time comparison. Not a competition limit.
        if r['actual_unique_source_rows_at_risk']>15:
            continue
        audit=installation_check(layout,r['station'],np.array(r['xyz']))
        r['installation']=audit
        if audit['verified']:
            r['comparison']=detailed_comparison(r,index,normal,valid,known,current,
                                                 eyes,rays,model,sample)
            if r['comparison']['measured_sample_endpoints_within_mount_reservation']:
                continue
            selected.append(r)
        if len(selected)==3:
            break
    receipt=dict(measured_rows=len(xyz),normals_supported=int(valid.sum()),
                 coarse_candidates=coarse_count,refined_candidates=len(refined),
                 selected=selected,refined=refined)
    print(json.dumps(receipt,indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--screen-receipt',type=Path)
    main(parser.parse_args().screen_receipt)
