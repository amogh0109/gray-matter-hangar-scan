"""Bounded verified calibration cache for exact native neighborhood queries."""
from collections import OrderedDict
from pathlib import Path
from types import SimpleNamespace
import numpy as np

from .r08_capture import digest,require
from .r09_density_probe import intervals
from .r10_dense_detail_plan import possible_centers
from .r08_calibration import transform
from .native import project
from .r10_native_store import Records


def neighborhoods(manifest,centers,radius=.027,*,cache_entries=24,stats=None):
    """Same measured range queries as R10, reusing each verified calibration."""
    centers=np.asarray(centers)
    require(centers.ndim==2 and centers.shape[1]==3 and np.isfinite(centers).all() and
            0<radius<=.028 and 1<=cache_entries<=32,'Invalid bounded measured query')
    clouds=[[] for _ in centers];heads=[[] for _ in centers];unknown=np.zeros(len(centers),int)
    cache=OrderedDict();count=dict(calibrations_read=0,cache_hits=0,range_spans=0,calibration_bytes=0)
    for span in manifest['spans']:
        eye,R=np.asarray(span['xyz']),np.asarray(span['rotation'])
        selected=range(len(centers))
        if span['kind']=='window':
            selected=np.flatnonzero(possible_centers(centers,eye,R,span['window']))
            if not len(selected):continue
        root=Path(span.get('calibration_stage',span['stage']))
        path=root/span['evidence'];key=(path,span['fit']['measurement_sha256'])
        if key in cache:
            a,e,pose,tables=cache[key];cache.move_to_end(key);count['cache_hits']+=1
        else:
            require(digest(path)==key[1],'Changed calibrated measured evidence')
            with np.load(path,allow_pickle=False) as z:
                a,e=z['full_azimuth'],z['full_elevation']
                pose=SimpleNamespace(origin=z['origin'],rotation=z['rotation'])
            tables=(np.cos(a),np.sin(a),np.cos(e),np.sin(e))
            cache[key]=(a,e,pose,tables)
            count['calibrations_read']+=1;count['calibration_bytes']+=path.stat().st_size
            if len(cache)>cache_entries:cache.popitem(last=False)
        ranges=[];owners=[]
        for i in selected:
            w=intervals(centers[i],eye,R,a,e,radius)
            if w is None:unknown[i]+=1
            elif len(w):
                ranges.append(w);owners.extend([i]*len(w))
        if not ranges:continue
        count['range_spans']+=1
        with Records(span) as records:
            for j,rec in enumerate(records.grouped_windows(np.concatenate(ranges),np.asarray(owners),len(centers))):
                if not len(rec):continue
                ids,z=rec['ray_index'],rec['range_m']
                require(np.isfinite(z).all() and np.all((z>=.4)&(z<=120.)) and
                        np.all(ids<len(a)*len(e)),'Invalid native measured records')
                xyz=transform(project(tables,ids,z,pose),span['fit'])
                xyz=xyz[np.linalg.norm(xyz-centers[j],axis=1)<=radius]
                if len(xyz):
                    clouds[j].append(xyz);heads[j].append(np.full(len(xyz),span['id'],np.int32))
    if stats is not None:stats.update(count)
    return [(np.concatenate(p) if p else np.empty((0,3),'<f4'),
             np.concatenate(h) if h else np.empty(0,np.int32),int(n))
            for p,h,n in zip(clouds,heads,unknown,strict=True)]
