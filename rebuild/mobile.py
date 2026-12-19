"""Plan from registered returns only. No mesh or simulator input to plan()."""
from pathlib import Path
import json
import math

import numpy as np
from .mobile_gaps import summarize
from .mobile_rig import SPEED, CONFIG
from scipy.ndimage import distance_transform_edt
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

STEP = .2
# Public hangar dimensions. Leave a perimeter exclusion for stationary hardware.
HALF = np.array([40.,36.])
SHAPE = tuple((2*HALF/STEP).astype(int))
LAUNCH = np.array([-36., 0.])  # nominal staging, not a simulator pose
KEEP = .95  # 0.625 m half diagonal plus cell, drift and braking reserve


def _write(out, report):
    out = Path(out)
    out.mkdir(exist_ok=True, parents=True)
    dest = out/'mobile.json'
    tmp = dest.with_suffix('.tmp')
    tmp.write_text(json.dumps(report, allow_nan=False, indent=2)+'\n', encoding='utf8')
    tmp.replace(dest)
    return report


def _grid(xy):
    return np.rint((xy+HALF)/STEP).astype(int)


def _graph(ok):
    ids = np.arange(ok.size).reshape(ok.shape)
    a, b, w = [], [], []
    for dx,dy in [(1,0),(0,1),(1,1),(1,-1)]:
        start = ok & np.roll(ok,(-dx,-dy),axis=(0,1))
        if dx*dy:
            start &= np.roll(ok,-dx,0) & np.roll(ok,-dy,1)
        row = ids[start]
        a.append(row)
        b.append(row+dx*SHAPE[1]+dy)
        w.append(np.full(len(row),STEP*math.hypot(dx,dy)))
    return coo_matrix((np.concatenate(w), (np.concatenate(a),np.concatenate(b))),
                      shape=(ok.size,ok.size)).tocsr()


def _candidates(counts, aims, ok, route_cost, gap):
    # Favor thinly observed boundaries with nearby corroborating returns.
    # Density is a heuristic, never a ground-truth coverage measurement.
    ids = np.argwhere(counts>0)
    if not len(ids):
        return []
    from scipy.ndimage import convolve
    neighbors = convolve((counts>0).astype(int),np.ones((3,3),int),mode='constant')
    density = counts[tuple(ids.T)]
    adjacent = neighbors[tuple(ids.T)]
    priority = (10-adjacent)*gap[tuple(ids.T)]*np.minimum(1.,density/3)
    samples = ids[np.argsort(-priority,kind='stable')]
    # A forward D435 can see below and above 0.378 m. Use only measured aims.
    angles = np.arange(16)*math.pi/8
    # Leave manoeuvring space between the guard and the measured target.
    offsets = np.column_stack((np.cos(angles),np.sin(angles)))
    p = aims[tuple(samples.T)]
    radius=np.maximum(2.4,.48+abs(p[:,2]-.37762)/math.tan(math.radians(27.)))
    c = _grid(p[:,None,:2]+offsets*radius[:,None,None])
    valid = ((c>=0)&(c<np.array(SHAPE))).all(2)
    i,j = np.nonzero(valid)
    c = c[i,j]
    cost = route_cost[tuple(c.T)]
    feasible = np.isfinite(cost) & ok[tuple(c.T)]
    i,c,cost = i[feasible],c[feasible],cost[feasible]
    if not len(i):
        return []
    start = c*STEP-HALF
    delta = p[i,:2]-start
    # Reject sightlines blocked by other measured returns. Absence is unknown.
    seen = np.argwhere(counts>0)*STEP-HALF
    tree=cKDTree(seen)
    gap=np.empty(len(i))
    for begin in range(0,len(i),16384):
        block=slice(begin,begin+16384)
        sight=start[block,None,:]+delta[block,None,:]*np.linspace(.22,.83,8)[None,:,None]
        gap[block]=tree.query(sight.reshape(-1,2))[0].reshape(-1,8).min(1)
    neighborhoods=cKDTree(p)
    covered=np.zeros(len(p),bool)
    candidates = []
    for k in np.argsort(cost + np.log1p(i)*1.2):
        if gap[k] < .16 and p[i[k],2]<.9:
            continue
        target = p[i[k]]
        if covered[i[k]]:
            continue
        candidates.append((c[k],target,math.atan2(delta[k,1],delta[k,0])))
        covered[neighborhoods.query_ball_point(target,1.2)]=True
    return candidates


def plan(cloud_path,out_dir):
    """Return a *proposal*. Unknown cells require independent positive rays before motion."""
    survey=summarize(cloud_path,out_dir)
    counts,occ,aims,total=(survey[k] for k in ('counts','occupied','aims','total'))
    report = dict(model='RB-KAIROS',config='mobile_config.json',path=[],stops=[],executed=[],
                  collisions=[],duration_s=0.,points=0,source_points=total,trajectory=[],visited=[],
                  status='No supported low observation goals',validated=False,
                  route_kind='proposal only, unknown space requires measured ray checks',
                  launch=LAUNCH.tolist(),map_file='mobile_map.npz',
                  gap_basis='Measured spacing, station overlap, propagated noise and observed edges. No surface truth.')
    if not counts.any():
        return _write(out_dir,report)
    occ[:11,:] = occ[-11:,:] = occ[:,:11] = occ[:,-11:] = True
    # Interior staircase in the known hangar map.
    occ[_grid(np.array([35.4,24]))[0]:, _grid(np.array([35.4,24]))[1]:] = True
    ok = (distance_transform_edt(~occ)*STEP >= KEEP) & ~survey['overhang']
    report['overhang_exclusions']=int(survey['overhang'].sum())
    start = tuple(_grid(LAUNCH))
    if not ok[start]:
        report['status']='Blocked at nominal staging by measured returns'
        return _write(out_dir,report)
    graph = _graph(ok)
    node = int(np.ravel_multi_index(start,SHAPE))
    cost,prev = dijkstra(graph,directed=False,indices=node,return_predecessors=True)
    goals = _candidates(counts,aims,ok,cost.reshape(SHAPE),survey['priority'])
    path = [node]
    elapsed = 0.
    while goals:
        if len(path)>1:
            cost,prev = dijkstra(graph,directed=False,indices=path[-1],return_predecessors=True)
        def expense(g):
            return cost[np.ravel_multi_index(tuple(g[0]),SHAPE)]
        grid,target,yaw = choice = min(goals,key=lambda g: expense(g)-2*survey['priority'][tuple(_grid(g[1][:2]))])
        goals=[g for g in goals if g is not choice]
        # Time and power are explicit execution limits. This optimistic
        # budget screens detours, actual turn/sweep duration is measured.
        travel = expense(choice)/SPEED+.8
        if elapsed+travel>CONFIG['power']['runtime_upper_s']:
            continue
        step = int(np.ravel_multi_index(tuple(grid),SHAPE))
        if not np.isfinite(cost[step]):
            continue
        segment = [step] if step==path[-1] else []
        while step!=path[-1]:
            segment.append(step)
            step=int(prev[step])
        path.extend(reversed(segment))
        elapsed+=travel
        ij=tuple(_grid(target[:2]))
        sigma=float(survey['uncertainty'][ij])
        report['stops'].append(dict(index=len(path)-1,aim=target.tolist(),yaw=float(yaw),
            row=int(survey['rows'][ij]),spacing_proxy_m=float(survey['spacing'][ij]),
            uncertainty_m=sigma if np.isfinite(sigma) else None,views=int(survey['views'][ij]),
            frontier=float(survey['frontier'][ij]),priority=float(survey['priority'][ij])))
    if report['stops']:
        xy = np.stack(np.unravel_index(path,SHAPE),axis=1)*STEP-HALF
        report.update(path=xy.round(5).tolist(),distance_m=float(np.linalg.norm(np.diff(xy,axis=0),axis=1).sum()),
                      travel_and_settle_lower_bound_s=float(elapsed),
                      status='Proposed observation route, awaiting free-space evidence')
    return _write(out_dir,report)


def execute(object_path,out_dir,*,limit_s=None):
    """Physics only. No object information is passed into plan()."""
    from .mobile_physics import check_route
    out = Path(out_dir)
    report = json.loads((out/'mobile.json').read_text(encoding='utf8'))
    check_route(Path(object_path),out,report,limit_s=limit_s)
    return _write(out,report)


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cloud',type=Path)
    parser.add_argument('out',type=Path)
    parser.add_argument('--physics-object',type=Path)
    opts = parser.parse_args()
    result = plan(opts.cloud,opts.out)
    if opts.physics_object:
        result = execute(opts.physics_object,opts.out)
    print(result['status'])

