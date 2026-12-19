"""Keep measured results separate from the mutable working outputs."""
from datetime import datetime
from pathlib import Path
import json
import math
import os
import re

ROOT = Path(__file__).resolve().parents[1]

def capture(title, report, settings=None, *, root=ROOT, timestamp=None):
    stamp = timestamp or datetime.now().astimezone()
    name = re.sub('[^a-z0-9]+','-',title.lower()).strip('-')[:70]
    history = root/'analysis/history'
    history.mkdir(exist_ok=True,parents=True)
    path = history/f"{stamp:%Y%m%d-%H%M%S-%f}-{name}.json"
    if 'stations' in report:
        group = report['stations']
        total = sum(s['points'] for s in group)
        accepted = sum(s['accepted'] for s in group)
        rms = math.sqrt(sum(s['rms']**2*s['accepted'] for s in group)/accepted) if accepted else None
        fine = 100*report['hits3']/report['samples']
        wide = 100*report['hits100']/report['samples']
    else:
        p = report['points']
        total,accepted,rms = p['total'],p['accepted'],p['rms_point_to_mesh_mm']
        fine,wide = [report['coverage'][r]['percent'] for r in ['3mm','100mm']]
    summary = dict(coverage_3mm_percent=fine,coverage_100mm_percent=wide,
                   rms_mm=rms,points=total,accepted=accepted,dropped=total-accepted)
    note = os.environ.get('SCAN_CHANGE','').strip().replace('\n',' ')
    snapshot = dict(time=stamp.isoformat(),title=title,change=note,settings=settings or {},
                    summary=summary,report=report)
    payload = json.dumps(snapshot,indent=2,allow_nan=False)
    rms_text = f'{rms:.4f} mm' if rms is not None else 'unavailable'
    entry = f"\n## {stamp:%Y-%m-%d %H:%M:%S %z} · {title}\n\n"
    if note:
        entry += note+"\n\n"
    entry += (f"**{fine:.4f}% within 3 mm** across {report['samples']:,} surface samples. "
              f"Within 100 mm, {wide:.4f}%. RMS {rms_text}. "
              f"{total:,} points, {accepted:,} accepted, {total-accepted:,} excluded. "
              f"[Run snapshot]({path.relative_to(root).as_posix()})\n")
    with path.open('x',encoding='utf-8') as f:
        f.write(payload+'\n')
    with (root/'EXPERIMENTS.md').open('a',encoding='utf-8') as f:
        f.write(entry)
    return path

def fixed_record(dest, data, **kwargs):
    stations=data['stations']
    placement='raised catwalk' if stations[4]['xyz'][2]>14 else 'original catwalk'
    if len(stations)>=9:
        placement+=', roof center'
    if len(stations)==10:
        placement+=', floor center'
    mode='targeted full resolution' if data['cols']==40960 else 'quarter resolution'
    return capture(f"{len(stations)} FARO scanners · {placement} · {mode}",data,
                   dict(dataset=dest.relative_to(ROOT).as_posix(),surface_seed=42),**kwargs)
