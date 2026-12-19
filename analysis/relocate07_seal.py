"""Release 07 relocation. Produce the standard fixed-stage subset of the raw acquisition seal.
Runs after acquisition only, on the fresh folder. Never reads a score or a reference.
"""
import argparse
import json
from pathlib import Path

from relocate07 import SEED, LAYOUT, SITES, sha, check, write


def seal(root):
    check(not (root/'fixed-stage.json').exists(), 'Already sealed')
    source=json.loads((root/'sealed.json').read_bytes())
    hashes=source['sha256']
    run=json.loads((root/'run.json').read_bytes())
    study=json.loads((root/'study.json').read_bytes())
    cfg=json.loads((root/(LAYOUT+'.json')).read_bytes())
    seats=json.loads((root/'physics-seating.json').read_bytes())
    ids=list(range(1,10))+list(range(11,18))
    check(not (root/'.measured').exists() and not (root/'scan.ply.part').exists(),'Stage incomplete')
    check(source['points']==run['points']==sum(s['points'] for s in run['stations']),'Count')
    check(study['acquire'] and study['layout']==run['layout']==cfg['id']==LAYOUT,'Layout')
    check(study['trial_layout_sha256']==hashes[LAYOUT+'.json'] and
          study['launcher_sha256']==sha(Path(__file__).with_name('relocate07.py')),'Configuration')
    check(run['profile']=='1/1' and run['native_seed']==SEED and run['sequence']==0,'Acquisition')
    check(run['installed_ids']==ids==[s['id'] for s in run['stations']] and
          not run['inverted_ids'] and not run['collisions'],'Stations')
    check({s['id']:s['xyz'] for s in cfg['stations'] if s['id'] in SITES}==SITES,'Positions')
    check(seats['verified'] and len(seats['planned_seating'])==48 and not seats['collisions'],'Contacts')
    names=['run.json','scan.ply','evidence/mobile_support.npz','physics-seating.json']
    names += [f'evidence/S{i:02}.{ext}' for i in ids for ext in ('npz','bin')]
    for name in hashes:
        if name!='scan.ply' and not name.endswith('.bin'):
            check(sha(root/name)==hashes[name],'Changed metadata '+name)
    for s in run['stations']:
        check((root/s['retained']).stat().st_size==8*s['points'],'Unexpected evidence size')
    # The pipeline independently streams and hashes every measured payload.
    receipt=dict(profile=run['profile'], fixed_processing_wall_s=source['elapsed_s'],
                 sha256={k:hashes[k] for k in names})
    temp=root/'fixed-stage.tmp'
    write(temp,receipt)
    temp.rename(root/'fixed-stage.json')
    print('Released for offline audit',run['points'],len(names),'files')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path)
    seal(p.parse_args().root)
