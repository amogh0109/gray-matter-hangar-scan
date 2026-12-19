"""Physical engineering bounds from sealed native detail acquisition records."""
import argparse
import collections
import json
from pathlib import Path

from rebuild.r08_capture import digest


def ledger(roots):
    full_s=3246;coarse_s=58;columns=80555;rows=32446
    accum=collections.defaultdict(lambda:[0,0.,0.,0])
    for i,root in enumerate(roots):
        record=json.loads((root/'result.json').read_bytes())
        for r in record['points']:
            if i==0 and r['branch']!='target':
                continue
            c0,c1,r0,r1=r['window']
            if r['rays']!=(c1-c0)*(r1-r0):
                raise ValueError('Wrong native window count')
            z=accum[r['id']]
            z[0]+=1;z[1]+=full_s*r['rays']/(columns*rows)
            z[2]+=full_s*(c1-c0)/columns;z[3]+=8*r['points']
    heads=[]
    for sid,(n,lower,upper,raw) in sorted(accum.items()):
        for_full={}
        for count in (1,2):
            duration=[count*full_s+coarse_s+lower,count*full_s+coarse_s+upper]
            for_full[str(count)]=dict(duration_s=duration,
                nominal_60W_wh=[t*60/3600 for t in duration],peak_95W_wh=[t*95/3600 for t in duration])
        heads.append(dict(id=sid,windows=n,detail_raster_lower_s=lower,detail_horizontal_allowance_s=upper,
                          detail_record_bytes=raw,full_and_coarse=for_full))
    return dict(model='Leica ScanStation P40',battery_nominal_wh=171.68,full_native_s=full_s,
                coarse_s=coarse_s,nominal_w=60,peak_w=95,
                source_receipts=[dict(path=str(r/'result.json'),sha256=digest(r/'result.json')) for r in roots],
                heads=heads,assumptions='Actual full-pitch rays, area-proportional raster lower estimate and conservative full-height horizontal allowance. Parallel distinct heads possible. Firmware bounds, setup, thermal behavior, seek and battery derating not measured.')


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('output',type=Path);p.add_argument('roots',type=Path,nargs='+')
    a=p.parse_args()
    with a.output.open('x',encoding='utf8') as f:
        json.dump(ledger(a.roots),f,indent=2)
