"""Offline-independent navigation support. Input files are fixed sensor observations only."""
import argparse
import json
from pathlib import Path
import hashlib
import numpy as np

from .r08_plan import clearance, measure, Mission, LAUNCH, STOW_SCREEN


def read(file):
    return json.loads(file.read_bytes())


def sha(file):
    with file.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()


def observations(folder,meta,log):
    from .r08_calibration import calibrate
    for station in meta['stations']:
        sid=station['id']
        path=folder/'evidence'/f'S{sid:02}.npz'
        with np.load(path,allow_pickle=False) as nav:
            entry={k:nav[k] for k in ('origin','rotation','ranges','azimuth','elevation')}
            fit=calibrate(entry,station)
        if fit['accepted']:
            entry['rotation']=np.asarray(fit['rotation_delta'])@entry['rotation']
            entry['origin']=entry['origin']+fit['translation_m']
            entry['ranges']=(entry['ranges']+fit['offset_m'])/(1.+fit['scale_ppm']*1.e-6)
        log.append(dict(id=sid,measurement_sha256=sha(path),accepted=bool(fit['accepted']),
                        xyz=entry['origin'].tolist(),rotation=entry['rotation'].tolist()))
        yield sid,entry


def support(job,*,destination=None):
    destination=job if destination is None else destination
    stage=job/'pass0'
    report=read(stage/'run.json')
    expected=read(stage/'fixed-stage.json')['sha256']
    log=[]
    clear,ids=clearance(observations(stage,report,log))
    if any(expected[f"evidence/S{s['id']:02}.npz"]!=s['measurement_sha256'] for s in log):
        raise ValueError("Navigation evidence changed")
    with np.load(stage/'evidence/mobile_support.npz',allow_pickle=False) as nav:
        if ids!=nav['sids'].tolist():
            raise ValueError("Support IDs")
        clear &= (nav['mask']!=0).all(axis=2)
    with (destination/'clearance.npz').open('xb') as f:
        np.savez_compressed(f,clear=clear,height_m=STOW_SCREEN,log=json.dumps(log))
    print('Measured navigation evidence',len(ids),'stations, traversed columns',int(clear.sum()),flush=True)


def build(job,*,raw=False,observe_block=None,progress=print,destination=None):
    destination=job if destination is None else destination
    source=job/('pass0' if raw else 'combined')
    report=read(source/'run.json')
    stations=report['stations']
    with np.load(destination/'clearance.npz',allow_pickle=False) as data:
        origins=json.loads(str(data['log']))
        if [s['id'] for s in origins]!=[s['id'] for s in stations]:
            raise ValueError('Navigation station mismatch')
        if not raw:
            for a,b in zip(origins,stations):
                np.testing.assert_allclose(a['xyz'],b['xyz'],atol=1e-9,rtol=0)
                np.testing.assert_allclose(a['rotation'],b['rotation'],atol=1e-9,rtol=0)
                if a['measurement_sha256']!=b['fit']['measurement_sha256']:
                    raise ValueError('Navigation correction differs')
        mask=data['clear']
    spans=stations if raw else [s for p in report['passes'] for s in p['stations']]
    index=measure(source/'scan.ply',spans,mask,compact=report.get('compact',False),
                  progress=progress,observe_block=observe_block)
    name='diagnostic' if raw else 'mission'
    with (destination/f'{name}.npz').open('xb') as f:
        np.savez(f,**index)
    m=Mission(index)
    choice=m.choose(np.r_[LAUNCH,0.])
    data=dict(points=index['total'],occupied_bins=len(index['rows']),first_plan=choice,log=m.log,
              status='Proposal only' if choice else 'No reachable measured target')
    with (destination/f'{name}.json').open('x') as f:
        json.dump(data,f,indent=2,allow_nan=False)
    print(data['status'],data['points'],data['occupied_bins'],'selected',choice and choice['row'],flush=True)
    return data


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('job',type=Path)
    p.add_argument('task',choices=('support','diagnostic','mission'))
    a=p.parse_args()
    if a.task=='support':
        support(a.job)
    else:
        build(a.job,raw=a.task=='diagnostic')
