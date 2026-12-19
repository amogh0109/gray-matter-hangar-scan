"""Registration consistency from stored measured rays only. No pose truth or mesh."""
import argparse
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from .engine_registration import Observation,estimate


def check(file):
    with np.load(file,allow_pickle=False) as z:
        az,el,depth=z["azimuth"],z["elevation"],z["ranges"]
        saved_origin,saved_rotation=z["origin"],z["rotation"]
    if depth.shape!=(len(az),len(el)):
        raise ValueError("Unexpected registration index shape")
    pose=estimate(Observation(az,el,depth))
    np.testing.assert_allclose(pose.origin,saved_origin,atol=1e-10,rtol=0)
    np.testing.assert_allclose(pose.rotation,saved_rotation,atol=1e-10,rtol=0)
    p,q=(estimate(Observation(az[i::2],el,depth[i::2])) for i in (0,1))
    return dict(station=file.stem,plane_rms_mm=1000*pose.rms_m,plane_inliers=pose.inliers,
                split_origin_mm=1000*float(np.linalg.norm(p.origin-q.origin)),
                split_rotation_arcsec=3600*float(np.rad2deg(Rotation.from_matrix(p.rotation.T@q.rotation).magnitude())))


def run(out,ids):
    rows=[check(out/"evidence"/f"S{sid:02}.npz") for sid in ids]
    data=dict(method="Fit even and odd azimuth columns of each measured navigation index independently.",
              limitation="Sensitivity to observation subset only. Shared angular or range bias can persist in both fits.",
              results=rows)
    for key in ("plane_rms_mm","split_origin_mm","split_rotation_arcsec"):
        values=[row[key] for row in rows]
        data[key]=dict(median=float(np.median(values)),maximum=max(values))
    return data


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("directory",type=Path)
    cli.add_argument("--ids",nargs="+",type=int)
    args=cli.parse_args()
    out=args.directory
    ids=args.ids or json.loads((out/"run.json").read_text(encoding="utf8"))["installed_ids"]
    data=run(out,ids)
    path=out/("pose-check-"+str(len(ids))+".json")
    with path.open("x",encoding="utf8") as dst:
        json.dump(data,dst,indent=2,allow_nan=False)
    print(path,{k:v for k,v in data.items() if isinstance(v,dict)})
