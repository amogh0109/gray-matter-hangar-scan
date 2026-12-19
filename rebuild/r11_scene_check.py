"""CPU-only R11 fixed/mobile scene validation. No sensor acquisition or motion."""
import argparse
from pathlib import Path
import shutil
import time
from .r11_runner import PoweredScene,ROOT
from .r08_capture import require,save,digest
from .r10_runner import FLOOR


def check(source,out,variant='original'):
    require(out.parent==Path('F:/GrayMatter-runs') and not out.exists() and
        shutil.disk_usage(out.parent).free>=FLOOR+25_000_000,'Use a fresh F: QA path above reserve')
    adapter=PoweredScene.load(variant)
    tick=time.monotonic()
    _,_,_,request,_,fixed,seats=adapter.prepare(source)
    fixed_power={fixed.geom(i).name for i in range(fixed.ngeom) if fixed.geom(i).name.startswith('PWR_')}
    require(len(fixed_power)>15 and all(fixed.geom(name).group[0]==3 for name in fixed_power),
            'Unexpected fixed powered geometry/ray group')
    fixed_geoms=fixed.ngeom
    del fixed
    mobile,data,mobile_seats=adapter.mobile(source)
    mobile_power={mobile.geom(i).name for i in range(mobile.ngeom) if mobile.geom(i).name.startswith('PWR_')}
    require(fixed_power==mobile_power and all(mobile.geom(name).group[0]==0 for name in mobile_power),
            'Powered mobile vision geometry differs from fixed scene')
    require(mobile.nq==13 and data.qpos.shape==(13,),'Unexpected mobile mechanism')
    require(adapter.identity()==request['source_hashes'],'Scene sources changed during QA')
    out.mkdir()
    save(out/'fixed-audit.json',seats);save(out/'mobile-audit.json',mobile_seats)
    result=dict(scope='CPU compiled physical scene and static contact audit; no acquisition or motion',
        fixed_geoms=fixed_geoms,mobile_geoms=mobile.ngeom,powered_geoms=len(fixed_power),
        mobile_qpos=mobile.nq,fixed_power_group=3,mobile_power_group=0,
        fixed_foot_seats=len(seats['planned_seating']),fixed_dock_seats=len(seats['power_seating']),
        mobile_foot_seats=len(mobile_seats['planned_seating']),mobile_dock_seats=len(mobile_seats['power_seating']),
        unexpected_fixed_contacts=len(seats['collisions']),unexpected_mobile_fixture_contacts=len(mobile_seats['collisions']),
        scene_source_hashes=request['source_hashes'],upload_sha256=request['upload_sha256'],
        fixed_audit_sha256=digest(out/'fixed-audit.json'),mobile_audit_sha256=digest(out/'mobile-audit.json'),
        layout_variant=variant,physical_layout_sha256=adapter.layout_sha256,physical_ready=False,wall_s=time.monotonic()-tick)
    save(out/'receipt.json',result)
    print('Powered R11 scene QA:',out,result['fixed_geoms'],result['mobile_geoms'],result['powered_geoms'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',type=Path,default=ROOT/'public/models/b787_10.stl')
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--layout',choices=('original','s04'),default='original')
    a=p.parse_args();check(a.source.resolve(strict=True),a.out.resolve(),a.layout)
