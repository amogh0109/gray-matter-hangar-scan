"""Fit public MR130 organized XYZ slopes. Calibration utility only. No live imports."""
import hashlib
import json
from pathlib import Path
import sys
import numpy as np


def fit(path):
    import zstandard
    raw=Path(path).read_bytes()
    digest=hashlib.sha256(raw).hexdigest()
    if digest!='12eed8c9e861214b83415e162c15be06ed2634f2a25ec909f01f78200f1fe115' or b'zivid2PlusMR130' not in raw:
        raise ValueError('Expected exact public 2.19 MR130 sample')
    # This public file has one standard Zstandard block of 1224 x 1024 XYZ float32.
    # Pin exact bytes and dimensions. No attempt to infer private lens parameters.
    frame=zstandard.ZstdDecompressor().decompress(raw[70975581:])
    if int.from_bytes(frame[:8],'little')!=1224*1024*3:
        raise ValueError('Sample XYZ array mismatch')
    p=np.frombuffer(frame[8:],'<f4').reshape(1024,1224,3)
    row,col=np.where(np.isfinite(p).all(axis=2)&(p[:,:,2]>0))
    x,y,z=p[row,col].astype(float).T
    target=np.column_stack((x/z,y/z))
    u,v=(col+.5)/612-1,(row+.5)/512-1
    held=(row//32+col//32)%5==0
    ids=np.flatnonzero(~held)[::8]
    def design(i):
        return np.column_stack([u[i]**a*v[i]**(d-a) for d in range(6) for a in range(d+1)])
    c=np.linalg.lstsq(design(ids),target[ids],rcond=None)[0]
    residual=np.linalg.norm(design(held)@c-target[held],axis=1)
    return dict(source='https://support.zivid.com/downloads/ZividSampleData2_19.zip',
                entry='FileCameraZivid2PlusMR130.zdf',sha256=digest,organized_size=[1224,1024],
                full_size=[2448,2048],valid=len(x),train=len(ids),holdout=int(held.sum()),
                holdout_slope_error_p50_p95_p99_max=np.quantile(residual,[.5,.95,.99,1]).tolist(),
                model='x/z and y/z polynomials in normalized pixel center u,v. 2x2 centers assumed.',
                approximate_fx_fy_cx_cy=[1224/c[2,0],1024/c[1,1],
                    1223.5-1224*c[0,0]/c[2,0],1023.5-1024*c[0,1]/c[1,1]],
                slope_coefficients=c.tolist())


if __name__=='__main__':
    result=fit(sys.argv[1])
    with Path(sys.argv[2]).open('x') as fp:
        json.dump(result,fp,indent=2)
