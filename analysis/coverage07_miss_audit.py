"""Read-only offline diagnosis of Release07 residual samples. Never feed back into planning."""
from pathlib import Path
from collections import Counter
import json,hashlib,argparse
import numpy as np
from scipy.spatial import cKDTree

HERE=Path(__file__).resolve().parent
PAIR=HERE/'history/20261217-054714-861695-safety-pair-edc4a7e5d4bd0ad6ec7603dc.json'
def sha(p):
    with p.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()

def check(c):
    if not c:
        raise ValueError('Evidence mismatch')

def diagnose(root):
    meta=json.loads((HERE/'coverage07/surface.json').read_bytes())
    binary=HERE/'coverage07/surface.bin'
    check(sha(binary)==meta['sha256'] and sha(PAIR)==meta['paired_sha256'])
    pair=json.loads(PAIR.read_bytes())
    check(sha(root/'fusion.json')==pair['provenance']['fusion_sha256'])
    f=json.loads((root/'fusion.json').read_bytes())
    ev=root/'mobile_evidence.npz'
    check(sha(ev)==pair['sha256'][ev.name])
    with np.load(ev,allow_pickle=False) as e:
        pp,dd,reason=e['raw_pixel'],e['raw_depth_mm'],e['reason']
    buf=np.fromfile(binary,dtype=[('p','<f4',(3,)),('c','<u4')])
    ids=np.flatnonzero(buf['c']==2)
    p=buf['p'][ids].astype(float)
    n=len(p)
    check(n==675)
    fx,fy,cx,cy=f['intrinsics_px']
    w,h=f['resolution']
    low,high=f['range_m']
    mount=np.array(f['mount_floor_m'])
    top=mount[2]+high*h/(2*fy)
    frames=f['frames']
    shape=(len(frames),n)
    inside=np.zeros(shape,bool)
    angular=np.zeros(shape,bool)
    supported=np.zeros(shape,bool)
    med,axial,nearest,raw,odom=[np.full(shape,np.inf) for _ in range(5)]
    stage=np.full(shape,-1,int)
    failed_consensus=np.zeros(shape,bool)
    raw_height=np.full(shape,np.nan)
    raw_range=np.full(shape,np.nan)
    distances=np.full(shape,np.inf)
    xy=np.zeros(shape+(2,),int)
    candidate_codes=set()
    def local(pose):
        x,y,yaw=pose
        c,s=np.cos(yaw),np.sin(yaw)
        return (p-[x,y,0.])@np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])-mount
    def xyz(pix,z):
        v,u=np.divmod(pix,w)
        d=z*.001
        return np.column_stack((d,(cx-u)*d/fx,(cy-v)*d/fy))
    def nearest_ids(points,query):
        tree=cKDTree(points,balanced_tree=False,compact_nodes=False,leafsize=32)
        return tree.query(query,workers=1)
    for k,frame in enumerate(frames):
        path=root/'depth'/f'{k:05d}.npy'
        check(sha(path)==frame['depth_sha256'])
        image=np.load(path,allow_pickle=False)
        check(image.shape==(h,w) and np.count_nonzero(image)==frame['valid'])
        obs=local(frame['estimate'])
        z,l,t=obs.T
        axial[k]=z
        angle=(z>0)&(np.abs(l)<=z*w/(2*fx))&(np.abs(t)<=z*h/(2*fy))
        angular[k]=angle
        valid=angle&(z>=low)&(z<=high)
        inside[k]=valid
        supported[k]=valid&frame['registration']['used']
        j=np.flatnonzero(valid)
        u=np.rint(cx-fx*l[j]/z[j]).astype(int).clip(0,w-1)
        v=np.rint(cy-fy*t[j]/z[j]).astype(int).clip(0,h-1)
        xy[k,j]=np.column_stack((u,v))
        nearest[k,j]=image[v,u]*.001
        for a,b,c in zip(j,u,v):
            patch=image[max(0,c-2):c+3,max(0,b-2):b+3]
            vals=patch[patch>0]
            if len(vals)>=13:
                med[k,a]=np.median(vals)*.001
        # Test all nonzero pixels in each frame, including outside the central projection.
        pix=np.flatnonzero(image)
        vec=xyz(pix,image.ravel()[pix])
        if len(vec):
            tree=cKDTree(vec,balanced_tree=False,compact_nodes=False,leafsize=32)
            raw[k],ii=tree.query(obs,workers=1)
            odom[k]=tree.query(local(frame['odometry']),workers=1)[0]
            stage[k]=np.where(vec[ii,2]+mount[2]<=.055,-2,-3)
            raw_height[k]=vec[ii,2]+mount[2]
            raw_range[k]=vec[ii,0]
            # Reproduce the 5x5 median test of just the nearest raw neighbours.
            vv,uu=np.divmod(pix[ii],w)
            delta=np.arange(-2,3)
            a=(vv[:,None,None]+delta[None,:,None]).clip(0,h-1)
            b=(uu[:,None,None]+delta[None,None,:]).clip(0,w-1)
            center=image[vv,uu].astype(float)
            median=np.median(image[a,b],axis=(1,2))
            failed_consensus[k]=np.abs(center-median)>np.maximum(3.,median*.011)
            del tree
        sl=slice(frame['raw_start'],frame['raw_start']+frame['raw_count'])
        check(np.array_equal(image.ravel()[pp[sl]],dd[sl]))
        candidates=xyz(pp[sl],dd[sl])
        if len(candidates):
            distances[k],ii=nearest_ids(candidates,obs)
            in_range=distances[k]<=.1
            stage[k,in_range]=reason[sl][ii[in_range]]
            candidate_codes.update(map(int,reason[sl][ii[in_range]]))
            keep=reason[sl]==0
            if keep.any():
                retained=nearest_ids(candidates[keep],obs)[0]
                check(retained.min()>.1)
    def categories(mask):
        closer=mask&(med<axial-.1)
        comparable=mask&(np.abs(med-axial)<=.1)
        farther=mask&np.isfinite(med)&(med>axial+.1)
        return dict(ever_in=int(mask.any(0).sum()),eligible_pairs=int(mask.sum()),
            consistent_nearer_all_views=int((mask.any(0)&(~mask|closer).all(0)).sum()),
            some_nearer=int(closer.any(0).sum()),some_similar=int(comparable.any(0).sum()),
            some_farther=int(farther.any(0).sum()),
            always_insufficient_depth=int((mask.any(0)&(~mask|~np.isfinite(med)).all(0)).sum()),
            invalid_central_pairs=int((mask&(nearest==0)).sum()))
    i=distances.argmin(0)
    j=raw.argmin(0)
    idx=np.arange(n)
    attr=np.where(distances.min(0)<=.1,stage[i,idx],np.where(raw.min(0)<=.1,stage[j,idx],-1))
    absent=inside.any(0)&(attr==-1)
    screen=inside.any(0)&(~inside|(med<axial-.1)).all(0)
    consensus=failed_consensus[j,idx]
    first=np.where((attr==-2)|(attr==-3),
               np.where(consensus,'image_consensus',np.where(raw_height[j,idx]<=.055,'height_gate',
                np.where((raw_range[j,idx]<low)|(raw_range[j,idx]>high),'range_gate','structure'))),'other')
    results=dict(run=meta['run_id'],surface_sha256=meta['sha256'],pair_sha256=sha(PAIR),
        misses=n,frames=len(frames),height_limit_m=top,above_max=int((p[:,2]>top).sum()),
        above_max_plus_100mm=int((p[:,2]>top+.1).sum()),angular=int(angular.any(0).sum()),
        all_frames=categories(inside),accepted_frames=categories(supported),
        frame_counts=dict(Counter(map(int,inside.sum(0)))),
        raw_close=int((raw.min(0)<=.1).sum()),close_foreground=int((distances.min(0)<=.1).sum()),
        old_odom_raw_close=int((odom.min(0)<=.1).sum()),raw_only_before_fit=int(((odom.min(0)<=.1)&(raw.min(0)>.1)).sum()),
        min_distance_to_cutoff_m=float(np.min(np.abs(raw.min(0)-.1))),
        cause_keys={'-1':'no raw neighbour','-2':'nearest raw below floor rejection height',
                    '-3':'nearest raw pre-foreground','1':'support','2':'depth disagreement',
                    '3':'unstable','4':'budget','5':'pose'},closest_stage=dict(Counter(map(int,attr))),
        in_view_stage=dict(Counter(map(int,attr[inside.any(0)]))),candidate_codes=sorted(candidate_codes))
    results.update(in_range_without_raw=int(absent.sum()),
        without_raw_nearer_every_time=int((absent&screen).sum()),
        without_raw_nearer_some_time=int((absent&(inside&(med<axial-.1)).any(0)).sum()),
        without_raw_center_nearer_all=int((absent&(~inside|((nearest>0)&(nearest<axial-.1))).all(0)).sum()),
        pre_foreground_nearest_first_gate=dict(Counter(first[(attr==-2)|(attr==-3)])))
    cases={}
    for name,flag in [('high',p[:,2]>top+.1),('screened',inside.any(0)&(~inside|(med<axial-.1)).all(0)&(attr==-1)),
                      ('near_floor',first=='height_gate'),('quality',attr==2),('pose',attr==5),('pre_filter',first=='image_consensus')]:
        choices=np.flatnonzero(flag)
        if not len(choices):
            continue
        a=choices[0]
        k=int((np.where(angular[:,a],axial[:,a],np.inf)).argmin() if name=='high' else
              (np.where(inside[:,a],axial[:,a],np.inf).argmin() if name=='screened' else
               (i[a] if attr[a]>0 else j[a])))
        cases[name]=dict(sample_id=int(ids[a]),xyz=p[a].tolist(),frame=k,time=frames[k]['t'],
            raw_neighbour_z_world_m=float(raw_height[k,a]),
            pose_used=frames[k]['registration']['used'],expected_z=float(axial[k,a]),
            uv=xy[k,a].tolist() if inside[k,a] else None,
            depth_center_m=float(nearest[k,a]) if np.isfinite(nearest[k,a]) else None,
            depth_patch_m=float(med[k,a]) if np.isfinite(med[k,a]) else None,
            closest_raw_m=float(raw[k,a]),closest_foreground_m=float(distances[k,a]) if np.isfinite(distances[k,a]) else None)
    results['examples']=cases
    return results

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    parser.add_argument('out',type=Path)
    args=parser.parse_args()
    data=json.dumps(diagnose(args.root),allow_nan=False,indent=2)
    with args.out.open('x',encoding='utf8') as f:
        f.write(data)
    print(data)
