"""Reach-stratified native support and footprint ranking for R15."""
import json
import math
import numpy as np
from scipy.spatial import cKDTree, ConvexHull, QhullError
from . import r08_plan as nav
from .r08_robot import REACH, DECK_Z, STOW
from .r08_mount import TOOL_T_OPTICAL
from .r09_deficiency import predicted
from .r10_detail import neighborhoods
from .r14_wrist_support import plane_probes
from .r15_native_support import add_archive
from .r14_wrist_footprint import FootprintRank, FootprintController
from .r09_robot_pass import FOCUS, FAR, NEAR, HALF_FOV, obstacles_near, ARM_TIME_SCALE
from .r08_motion import SPEED
from .r11_active_localization import projected_factor, transit
from .r08_optical import CFG


def anchor_selection(index, manifest, mission, pose, count=384):
    """Screen the entire measured patch map against reachable known-free floor."""
    route=nav.route(mission.safe(),pose)
    if route is None:
        raise ValueError('No measured-clear launch route')
    score,pitch,frontier=predicted(index,manifest)
    pts=index['xyz']
    normals=index['normals']
    reachable=np.zeros(len(pts),bool)
    merit=np.full(len(pts),-np.inf)
    radius=REACH+np.linalg.norm(TOOL_T_OPTICAL[:3,3])
    limits=np.array(nav.SHAPE)
    for start in range(0,len(pts),512):
        p=pts[start:start+512]
        n=normals[start:start+512]
        cells=nav._grid(p[:,None,:2]+mission.ring[None,:,:])
        inside=((cells>=0)&(cells<limits)).all(2)
        cells=np.clip(cells,0,limits-1)
        cost=route[1][cells[:,:,0],cells[:,:,1]]
        cost[~inside]=np.inf
        base=np.empty((*cost.shape,3))
        base[:,:,:2]=cells*nav.STEP-nav.HALF
        base[:,:,2]=DECK_Z
        delta=p[:,None,:]-base
        d=np.linalg.norm(delta,axis=2)
        direct=delta/np.maximum(d[:,:,None],1e-6)
        inc=np.abs(np.einsum('ijk,ik->ij',direct,n))
        signed=np.sign(np.einsum('ijk,ik->ij',direct,n))
        aligned=n[:,None,:]*signed[:,:,None]
        best=np.zeros_like(cost)
        for direction,incidence in ((direct,inc),(aligned,np.ones_like(inc))):
            for dist in (FOCUS,1.7,2.2):
                reach=np.linalg.norm(delta-direction*dist,axis=2)
                valid=(reach<=radius)&(incidence>=.3)&np.isfinite(cost)
                quality=np.where(valid,incidence/((1+cost/25)*(1+dist/3)),0.)
                best=np.maximum(best,quality)
        q=best.max(1)
        ids=slice(start,start+len(p))
        reachable[ids]=(q>0)&(index['witness_count'][ids]>=4)&(np.linalg.norm(n,axis=1)>.9)
        merit[ids]=score[ids]*(.5+.5*q)
    ids=np.flatnonzero(reachable)
    order=ids[np.argsort(-merit[ids],kind='stable')]
    # Stratification covers the entire observable reachable map, and then
    # samples distinctly deficient patches in a second, finer-scale pass.
    chosen=[];used=set()
    for scale in (.9,.45,.2):
        tiles=set()
        for i in order:
            tile=tuple(np.floor(pts[i]/scale).astype(int))
            if tile in tiles or int(i) in used:
                continue
            chosen.append(int(i));used.add(int(i));tiles.add(tile)
            if len(chosen)>=count:
                break
        if len(chosen)>=count:
            break
    return chosen,dict(observed_patches=len(pts),optimistic_reachable_patches=len(ids),
                       selected=len(chosen),score='measured pitch, spacing, frontier and optimistic reachable incidence/cost',
                       estimated_pitch_quantiles_m=np.quantile(pitch[chosen],[0,.5,.9,1]).tolist())


def build(manifest,index,manifest_sha,prior_jobs,mission,pose,*,count=384,progress=print):
    chosen,stats=anchor_selection(index,manifest,mission,pose,count)
    progress(f'Reach-stratified anchors {stats}')
    probes=[];normals=[];patches=[];fixed=[]
    # One grouped native request per span. Records.grouped_windows decodes
    # each touched native range block once even when several anchors overlap.
    for i,(p,_,incomplete) in zip(chosen,neighborhoods(manifest,index['xyz'][chosen]),strict=True):
        result=plane_probes(index['xyz'][i],p,incomplete)
        if result is None:
            continue
        xyz,n,d=result
        probes.append(xyz);normals.append(np.broadcast_to(n,xyz.shape))
        patches.append(np.full(len(xyz),i,int));fixed.append(d)
    if not probes:
        raise ValueError('No measured enclosed reach-stratified neighborhoods')
    support=dict(probes=np.concatenate(probes),normals=np.concatenate(normals),
                 patch_index=np.concatenate(patches),fixed_distance_m=np.concatenate(fixed),
                 manifest_sha256=manifest_sha)
    support['distance_m']=support['fixed_distance_m'].copy()
    support['selection_stats_json']=json.dumps(stats)
    progress(f'Native neighborhoods complete: {len(probes)} patches, {len(support["probes"])} probes')
    add_archive(support,prior_jobs,manifest_sha,progress)
    return support


class ReachFootprintRank(FootprintRank):
    """Compare whole observed optical footprints, with independent native probes."""
    def __init__(self,mission):
        super().__init__(mission)
        ix=mission.index
        self.probe_tree=cKDTree(mission.support['probes'])
        self.patch_tree=cKDTree(ix['xyz'])
        self.patch_area=np.zeros(len(ix['xyz']))
        max_area=float(ix['patch_size_m'])**2
        for i in np.flatnonzero((ix['witness_count']>=3)&(np.linalg.norm(ix['normals'],axis=1)>.9)):
            normal=ix['normals'][i].astype(float)
            normal/=np.linalg.norm(normal)
            tangent=np.cross(normal,np.eye(3)[np.argmin(abs(normal))])
            tangent/=np.linalg.norm(tangent)
            axes=np.column_stack((tangent,np.cross(normal,tangent)))
            points=ix['witnesses'][i,:ix['witness_count'][i]].astype(float)
            points=(points-ix['xyz'][i])@axes
            try:
                self.patch_area[i]=min(max_area,ConvexHull(points).volume)
            except QhullError:
                pass
        count=np.bincount(mission.support['patch_index'],minlength=len(self.patch_area))
        self.weights=self.patch_area[mission.support['patch_index']]/np.maximum(1,count[mission.support['patch_index']])
        self.probe_count=count

    def _project(self,xyz,normal,T):
        q=(xyz-T[:3,3])@T[:3,:3]
        z=q[:,2];d=np.linalg.norm(q,axis=1)
        incidence=np.abs(np.einsum('ij,ij->i',xyz-T[:3,3],normal))/np.maximum(d,.001)
        use=(z>=NEAR)&(z<=FAR)&(incidence>=.3)&(abs(q[:,:2])<=.90*z[:,None]*HALF_FOV).all(1)
        return q,incidence,use

    def estimate(self,T,*,occlusion=False):
        s=self.mission.support
        ids=np.array(self.probe_tree.query_ball_point(T[:3,3],FAR*1.2),int)
        pids=np.array(self.patch_tree.query_ball_point(T[:3,3],FAR*1.2),int)
        q,inc,valid=self._project(s['probes'][ids],s['normals'][ids],T)
        ix=self.mission.index
        qp,ip,valid_p=self._project(ix['xyz'][pids],ix['normals'][pids],T)
        if occlusion and (valid.any() or valid_p.any()):
            # Depth screen uses every nearby measured witness, including
            # previously dense surfaces, and both numerator and denominator.
            v=self.witness[self.tree.query_ball_point(T[:3,3],FAR*1.25)]
            v=(v-T[:3,3])@T[:3,:3]
            v=v[(v[:,2]>.02)&(abs(v[:,:2])<=1.1*v[:,2,None]*HALF_FOV).all(1)]
            if len(v):
                bins=np.floor(v[:,:2]/v[:,2:]*100).astype(np.int64)
                key=bins[:,0]*10000+bins[:,1]
                order=np.argsort(key);unique,first=np.unique(key[order],return_index=True)
                nearest=np.minimum.reduceat(v[order,2],first)
                def clear(q,valid):
                    i=np.flatnonzero(valid)
                    b=np.floor(q[i,:2]/q[i,2:]*100).astype(np.int64)
                    keys=b[:,0]*10000+b[:,1]
                    k=np.searchsorted(unique,keys);safe=np.minimum(k,len(unique)-1)
                    valid[i]&=(k==len(unique))|(unique[safe]!=keys)|(q[i,2]<=nearest[safe]+.05)
                clear(q,valid);clear(qp,valid_p)
        unresolved=valid&(s['distance_m'][ids]>.003)
        missing=ids[unresolved];visible=ids[valid]
        w=self.weights[missing]
        sigma=np.interp(q[unresolved,2],CFG['noise']['z_m'],CFG['noise']['point_sigma_mm'])
        quality=inc[unresolved]/(np.maximum(1.,q[unresolved,2]/FOCUS)*(1+(sigma/3.)**2))
        area=float(w.sum());observed=float(self.patch_area[pids[valid_p]].sum())
        observed=max(observed,area,float(self.weights[visible].sum()))
        fraction=area/max(observed,1e-12)
        return dict(visible=len(visible),missing=len(missing),missing_fraction=fraction,
                    weighted_gain=float(w@quality),sampled_area_m2=len(missing)*9e-6,
                    patches=len(np.unique(s['patch_index'][missing])),
                    observed_patch_footprint_proxy_m2=observed,
                    unresolved_patch_area_proxy_m2=area,
                    exact_probe_fraction=len(missing)/max(1,len(visible)),
                    observed_patches=int(valid_p.sum()))

    @staticmethod
    def useful(metric):
        return metric['missing']>=6 and (metric['missing_fraction']>=.035 or metric['missing']>=40)

    def global_view(self,robot,pose,q,active,raw):
        mission=self.mission;routes=nav.route(mission.safe(),pose)
        if routes is None:return None
        optics=robot.fk(q,pose,optical=True);candidates=[]
        for i in self.target_ids():
            aim=mission.index['xyz'][i].astype(float);n=mission.index['normals'][i].astype(float)
            if np.linalg.norm(n)<.9:continue
            n/=np.linalg.norm(n)
            cells=np.unique(nav._grid(aim[:2]+mission.ring),axis=0)
            cells=cells[((cells>=0)&(cells<np.array(nav.SHAPE))).all(1)]
            costs=routes[1][tuple(cells.T)];good=np.isfinite(costs)
            cells,costs=cells[good],costs[good]
            if not len(cells):continue
            xy=cells*nav.STEP-nav.HALF;origin=np.column_stack((xy,np.full(len(xy),DECK_Z)))
            facing=aim-origin;facing/=np.linalg.norm(facing,axis=1,keepdims=True)
            aligned=n[None,:]*np.where(facing@n>=0,1.,-1.)[:,None]
            for directions,standoff in ((aligned,FOCUS),(facing,FOCUS),(facing,1.7),(aligned,1.7),(facing,2.2)):
                eye=aim-directions*standoff;reach=np.linalg.norm(eye-origin,axis=1)
                merit=reach+.035*costs;merit[reach>REACH+np.linalg.norm(TOOL_T_OPTICAL[:3,3])]=np.inf
                chosen=[];tested=0
                for k in np.argsort(merit,kind='stable'):
                    if not np.isfinite(merit[k]):break
                    if any(np.linalg.norm(xy[k]-xy[h])<.8 for h in chosen):continue
                    yaw=math.atan2(aim[1]-xy[k,1],aim[0]-xy[k,0]);base=np.r_[xy[k],yaw]
                    T=self._target(aim,base,directions[k],standoff,optics[:3,:3])
                    if T is None:continue
                    preview=dict(xy=base[:2],aim=aim,yaw=yaw,localization_camera=T)
                    if mission.repeated(preview):continue
                    metric=self.estimate(T);tested+=1
                    if self.useful(metric):
                        chosen.append(k)
                        score=metric['weighted_gain']*(.2+.8*metric['missing_fraction'])/(8+costs[k]/SPEED)
                        candidates.append((score,int(i),base,cells[k],float(costs[k]),T))
                    if len(chosen)==2 or tested>=5:break
        shortlist=[]
        seen=set()
        for _,i,base,cell,cost,T in sorted(candidates,key=lambda v:-v[0]):
            aim=mission.index['xyz'][i]
            key=(*np.floor(aim/.65).astype(int),*np.floor(base[:2]/.8).astype(int),*np.round(T[:3,2]*3).astype(int))
            if key in seen:continue
            seen.add(key)
            if len(seen)>128:break
            metric=self.estimate(T,occlusion=True)
            if not self.useful(metric):continue
            # Existing measured-map normals (not the hypothetical probes)
            # supply independent registration observability prediction.
            ids=self.tree.query_ball_point(T[:3,3],FAR*1.5)
            factor=projected_factor(self.witness[ids],self.normals[ids],T,base)
            if factor is None:continue
            j=factor.jacobian[:,:3];eig=np.linalg.eigvalsh(j.T@j)
            if eig[0]<=max(1e-10,eig[-1]*1e-6):continue
            path=nav.extract(routes,cell);J=transit(raw,path,base[2]);info=active.summary(factor,J)
            sigma=info['final_point_std_mm']
            score=metric['weighted_gain']*(.2+.8*metric['missing_fraction'])/((8+cost/SPEED)*(1+sigma/3))
            shortlist.append((score,i,base,path,cost,T,metric,info))
            if len(shortlist)>=64:break
        high_gain=sorted(shortlist,key=lambda v:-v[0])[:12]
        strong_geometry=sorted(shortlist,key=lambda v:(v[7]['final_point_std_mm'],-v[0]))[:12]
        checks=list({id(v):v for v in [*high_gain,*strong_geometry]}.values())
        feasible=[]
        for score,i,base,path,cost,T,metric,info in checks:
            lm=obstacles_near(mission,base);goal=robot.ik(T,base,seed=STOW,optical=True)
            if goal is None:continue
            deploy=robot.trajectory(STOW,goal,base,lm)
            back=robot.trajectory(goal,STOW,base,lm) if deploy['status']=='OK' else None
            if back is None or back['status']!='OK':continue
            duration=6+cost/SPEED+ARM_TIME_SCALE*(deploy['duration_s']+back['duration_s'])
            score=metric['weighted_gain']*(.2+.8*metric['missing_fraction'])/(duration*(1+info['final_point_std_mm']/3))
            feasible.append((score,i,base,path,cost,T,metric,info,duration))
        if feasible:
            # Prefer a candidate whose conditional viewpoint information is
            # already within the 3 mm planning allocation. Otherwise rank
            # measured deficits and uncertainty jointly, without claiming
            # an unobserved pose or dropping actual acceptance criteria.
            _,i,base,path,cost,T,metric,info,duration=max(feasible,key=lambda v:(v[7]['final_point_std_mm']<=3.,v[0]))
            job=mission.choice(i,base[:2],base[2],path,cost,False)
            job.update(localization_camera=T.tolist(),localization_only=False,footprint=metric,
                       footprint_information=info,footprint_candidates=len(candidates),
                       measured_clear_candidates=len(feasible),estimated_minimum_view_cycle_s=duration,best_feasible_point_sigma_mm=min(v[7]['final_point_std_mm'] for v in feasible))
            return job
        return None

    def target_ids(self):
        # Rank distinct neighborhood footprints before expensive IK. This
        # is refreshed after every accepted native cloud updates distances.
        s=self.mission.support
        missing=s['distance_m']>.003
        weights=np.bincount(s['patch_index'][missing],weights=self.weights[missing],minlength=len(self.patch_area))
        ids=np.flatnonzero(weights>0)
        if not len(ids):return ids
        near=self.patch_tree.query_ball_point(self.mission.index['xyz'][ids],.65)
        merit=np.array([weights[i]+sum(weights[j] for j in ls) for i,ls in zip(ids,near,strict=True)])
        order=ids[np.argsort(-merit,kind='stable')]
        chosen=[];seen=set()
        for i in order:
            tile=tuple(np.floor(self.mission.index['xyz'][i]/.45).astype(int))
            if tile in seen:continue
            seen.add(tile);chosen.append(i)
        # The full map remains in the ranker; exhaustive local candidates
        # across measured unresolved strata remain available to R14 search.
        return np.array(chosen,int)


class ReachFootprintController(FootprintController):
    def install_support(self,support):
        self.mission.set_support(support)
        self.footprint=ReachFootprintRank(self.mission)
        self.log['wrist_footprint_initial']=dict(probes=len(support['probes']),
               unresolved=self.mission.initial_deficit,rank='reach-stratified whole observed footprint')


