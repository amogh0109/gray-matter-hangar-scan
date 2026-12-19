"""Measured-surface strip planning. No object geometry or assessment inputs."""
import math
import numpy as np
from scipy.spatial import cKDTree
from . import r08_plan as old

PATCH = .20
STEP = .38
MAX_STEP = .66
WITNESSES = 5


def keys(points, size):
    cells = np.floor((points+old.OFF)/size).astype(np.int64)+4096
    if (cells < 0).any() or (cells >= 8192).any():
        raise ValueError('Measured point outside bounded spatial index')
    return (cells[:, 0] << 26) | (cells[:, 1] << 13) | cells[:, 2]


def refine(index, samples, rows, stride, spans):
    """Create 20 cm patches with actual measured witnesses and density estimates."""
    points = np.asarray(samples, dtype='<f4')
    rows = np.asarray(rows, dtype=np.int64)
    if points.shape != (len(rows), 3) or not np.isfinite(points).all():
        raise ValueError('Invalid measured samples')
    height = old.AXLE+old.DECK_Z+old.MAX_RAY
    pick = (points[:, 2] >= .055) & (points[:, 2] < height)
    points, rows = points[pick], rows[pick]
    cell = keys(points, PATCH)
    order = np.argsort(cell, kind='stable')
    cell, points, rows = cell[order], points[order], rows[order]
    starts = np.r_[0, np.flatnonzero(cell[1:] != cell[:-1])+1]
    ends = np.r_[starts[1:], len(cell)]
    span_end = np.array([s['offset']+s['points'] for s in spans])
    span_id = np.array([s['id'] for s in spans])
    goals, goal_ids, normals, witnesses, witness_counts, masks = [], [], [], [], [], []
    for start, end in zip(starts, ends):
        p, row = points[start:end], rows[start:end]
        center = p.mean(axis=0)
        mid = int(np.argmin(np.sum((p-center)**2, axis=1)))
        goals.append(p[mid])
        goal_ids.append(row[mid])
        ids = np.unique(span_id[np.searchsorted(span_end, row, side='right')])
        masks.append(sum(1 << (int(s)-1) for s in ids))
        normal = np.zeros(3)
        if len(p) >= 6:
            delta = p-center
            eig, basis = np.linalg.eigh(delta.T@delta/len(p))
            if eig[0] < .15*eig[1] and eig[1] > 1.e-6:
                normal = basis[:, 0]
        normals.append(normal)
        chosen = [mid]
        d = np.sum((p-p[mid])**2, axis=1)
        for _ in range(min(WITNESSES, len(p))-1):
            j = int(np.argmax(d))
            if d[j] <= 0:
                break
            chosen.append(j)
            d = np.minimum(d, np.sum((p-p[j])**2, axis=1))
        witness_counts.append(len(chosen))
        witnesses.append(p[chosen+[mid]*(WITNESSES-len(chosen))])
    goals = np.asarray(goals, '<f4')
    _, near = cKDTree(index['xyz']).query(goals)
    counts = ends-starts
    views = np.array([int(v).bit_count() for v in masks])
    spacing = PATCH/np.sqrt(np.maximum(1, counts*stride))
    border = index['frontier'][near]
    uncertainty = index['fit_m'][near]
    priority = 1/np.sqrt(views)+border+np.minimum(3,spacing/.003)+.5*np.minimum(3,uncertainty/.003)
    return dict(index, xyz=goals, rows=np.asarray(goal_ids,np.int64), views=views,
                sources=np.asarray(masks,np.uint32), priority=priority, spacing_m=spacing,
                fit_m=uncertainty, counts=counts, frontier=border, normals=np.asarray(normals),
                witnesses=np.asarray(witnesses,'<f4'), witness_count=np.asarray(witness_counts),
                patch_size_m=PATCH, patch_stride=int(stride))


class PatchMission(old.Mission):
    """Prioritize weak measured patches and sweep adjacent overlapping views."""
    def __init__(self, index):
        super().__init__(index)
        self.wrist_cells = set()
        self.last = None
        self.direction = None

    def eligible(self, i):
        return not self.done[i] and len(self.retries.get(int(self.rows[i]), [])) < 3

    def choice(self, i, xy, yaw, path, cost, local):
        return dict(row=int(self.rows[i]), aim=self.index['xyz'][i].tolist(),
                    xy=np.asarray(xy).tolist(), yaw=float(yaw), path=np.asarray(path).tolist(),
                    travel_m=float(cost), views=int(self.index['views'][i]),
                    priority=float(self.index['priority'][i]), local=bool(local),
                    normal=self.index['normals'][i].tolist(),
                    attempt=len(self.retries.get(int(self.rows[i]), []))+1)

    def choose_local(self, pose, previous_choice=None):
        candidates = self.local_candidates(pose, previous_choice)
        result = next(candidates, None)
        if result is not None:
            self.log.append(dict(reason='overlapping adjacent patch',result='planned',plan=result))
        return result

    def local_candidates(self, pose, previous_choice=None):
        """Rank nearby targets for the robot's independent IK and overlap tests."""
        anchor = previous_choice or self.last
        if anchor is None:
            return
        target = np.array(anchor['aim'])
        candidates = np.asarray(self.tree.query_ball_point(target, MAX_STEP), int)
        if not len(candidates):
            return
        delta = self.index['xyz'][candidates]-target
        d = np.linalg.norm(delta,axis=1)
        reach = np.linalg.norm(self.index['xyz'][candidates]-[pose[0],pose[1],old.AXLE+old.DECK_Z],axis=1)
        allowed = (d >= PATCH*.7) & (reach <= old.MAX_RAY)
        allowed &= np.array([self.eligible(i) and not any(np.cos(pose[2]-a)>=.80
            for a in self.retries.get(int(self.rows[i]),[])) for i in candidates])
        score = self.index['priority'][candidates]/(1+4*np.abs(d-STEP))
        if self.direction is not None:
            score *= 1+.4*np.maximum(0,delta@self.direction/np.maximum(d,1.e-6))
        score[~allowed] = -np.inf
        for j in np.argsort(-score,kind='stable'):
            if not np.isfinite(score[j]):
                break
            i = int(candidates[j])
            yield self.choice(i, pose[:2], pose[2], [pose[:2]], 0, True)

    def choose(self, estimate, reason='initial'):
        paths = old.route(self.safe(),estimate)
        if paths is None:
            self.log.append(dict(reason=reason,result='hold: unsupported starting footprint'))
            return None
        candidates = np.flatnonzero(~self.done)
        a = self.index['xyz']
        dz = a[candidates,2]-(old.AXLE+old.DECK_Z)
        d = np.linalg.norm(a[candidates,:2]-estimate[:2],axis=1)
        order = candidates[np.argsort(-self.index['priority'][candidates]/(2+d+4*np.maximum(abs(dz)-2,0)),kind='stable')]
        best, best_score, inspected = None, -np.inf, 0
        for i in order:
            if not self.eligible(i):
                continue
            aim = a[i]
            cells = old._grid(aim[:2]+self.ring)
            cells = cells[((cells>=0)&(cells<old.SHAPE)).all(1)]
            cells = cells[np.isfinite(paths[1][tuple(cells.T)])]
            if not len(cells):
                continue
            xy = cells*old.STEP-old.HALF
            delta = aim[:2]-xy
            yaw = np.arctan2(delta[:,1],delta[:,0])
            dist = np.hypot(np.linalg.norm(delta,axis=1),aim[2]-old.AXLE-old.DECK_Z)
            valid = dist <= old.MAX_RAY
            for bearing in self.retries.get(int(self.rows[i]),[]):
                valid &= np.cos(yaw-bearing)<.80
            if not valid.any():
                continue
            cost = paths[1][tuple(cells.T)]
            normal = self.index['normals'][i]
            look = np.column_stack((-delta,np.full(len(xy),old.AXLE+old.DECK_Z-aim[2])))
            incidence = np.abs(look@normal)/np.maximum(dist,1.e-6)
            score = self.index['priority'][i]*(.65+.35*incidence)/(1+cost+2*np.abs(dist-2.0))
            score[~valid] = -np.inf
            j = int(np.argmax(score))
            if score[j]>best_score:
                best_score = score[j]
                best = self.choice(i,xy[j],yaw[j],old.extract(paths,cells[j]),cost[j],False)
            inspected += 1
            if inspected>=64:
                break
        self.log.append(dict(reason=reason,result='planned' if best else 'no reachable measured patches',plan=best))
        return best

    def feedback(self, choice, record, points):
        p = np.asarray(points)
        self.retries.setdefault(choice['row'],[]).append(choice['yaw'])
        confirmed, new_cells = 0, 0
        if record['accepted']:
            if p.shape!=(record['points'],3) or not len(p) or not np.isfinite(p).all():
                raise ValueError('Invalid accepted measurement')
            lo, hi = p.min(axis=0)-PATCH, p.max(axis=0)+PATCH
            ids = np.flatnonzero(~self.done & ((self.index['xyz']>=lo)&(self.index['xyz']<=hi)).all(1))
            if len(ids):
                tree = cKDTree(p)
                witness = self.index['witnesses'][ids]
                d = tree.query(witness.reshape(-1,3),distance_upper_bound=.003)[0].reshape(-1,WITNESSES)
                valid = np.arange(WITNESSES)[None,:]<self.index['witness_count'][ids,None]
                hits = (np.isfinite(d)&valid).sum(axis=1)
                closed = ids[hits>=np.ceil(.8*self.index['witness_count'][ids])]
                self.done[closed] = True
                confirmed = len(closed)
            cells = np.unique(keys(p,.02))
            before = len(self.wrist_cells)
            self.wrist_cells.update(map(int,cells))
            new_cells = len(self.wrist_cells)-before
            self.seen.append(p[::max(1,len(p)//20000)].copy())
            if self.last is not None:
                delta = np.array(choice['aim'])-np.array(self.last['aim'])
                norm = np.linalg.norm(delta)
                self.direction = delta/norm if .05<norm<=MAX_STEP else None
            self.last = choice
        self.log.append(dict(reason='accepted depth' if record['accepted'] else record['reason'],
                             row=choice['row'],confirmed=confirmed,new_wrist_voxels=new_cells,
                             patch_witness_distance_m=.003,wrist_voxel_m=.02))
        return confirmed
