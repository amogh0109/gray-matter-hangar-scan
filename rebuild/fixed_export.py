"""Rebuild support audit and optional local MJCF export. Does not read object data."""
import argparse
from pathlib import Path
import json

from .hardware import acquisition_budget, mjcf_parts, sensor_config, station_subset


def export_local(destination, mode):
    import mujoco as mj
    out = Path(destination)
    a,b,files = mjcf_parts(station_subset(mode))
    xml = f'<mujoco model="FARO heads only"><asset>{a}</asset><worldbody>{b}</worldbody></mujoco>'
    # Validate first, then export the same mesh bytes. Never overwrite other runs.
    mj.MjModel.from_xml_string(xml, assets=files)
    out.mkdir(exist_ok=False,parents=True)
    for name,raw in files.items():
        (out/name).write_bytes(raw)
    (out/'fixed.xml').write_text(xml,encoding='utf-8')
    (out/'LOCAL_ONLY.txt').write_text(
        'Jason K. / FARO Focus Premium Scanner, 3D Warehouse 54dd62fd-6596-476e-bfea-2a1dad5b1eac. '
        'Adapted for local testing. Redistribution rights unverified. No supports or site approval.\n',
        encoding='utf-8')
    return mj.MjModel.from_xml_path(str(out/'fixed.xml')).ngeom


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode',choices=['nine','upright','floor'],default='nine')
    parser.add_argument('--export',type=Path,help='New private directory for MJCF and STL files')
    parser.add_argument('--profile',choices=sensor_config()['profiles'],default='1/32')
    parser.add_argument('--scan-s',type=float,help='Provide measured scan duration if known')
    parser.add_argument('--idle-s',type=float,default=0)
    args=parser.parse_args()
    checks=acquisition_budget(args.profile,count=len(station_subset(args.mode)),
                              scan_s=args.scan_s,idle_s=args.idle_s)
    if args.export:
        checks['exported_geoms']=export_local(args.export,args.mode)
    print(json.dumps(checks,indent=2))
