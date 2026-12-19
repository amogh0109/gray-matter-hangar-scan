"""Rank previously accepted measured poses as recovery targets, never priors."""
import numpy as np


def recovery_targets(base_estimate, frames, *, limit=8):
    """The caller still checks free space, reach, visibility and fresh registration.

    frames contains accepted fusion receipts from the same measured scene.
    Return target poses, source IDs, and recorded fit quality. Do not use an
    old pose as a current observation or assign its covariance to the rover.
    """
    base=np.asarray(base_estimate,float)
    if base.shape!=(3,) or not np.isfinite(base).all():
        raise ValueError('Current measured base estimate required')
    candidates=[]
    for i,receipt in enumerate(frames):
        if not receipt.get('accepted') or receipt.get('normal_rank')!=6:
            continue
        if receipt.get('updated_base_estimate') is None or receipt.get('updated_base_covariance') is None:
            continue
        p=np.asarray(receipt['updated_base_estimate'],float)
        C=np.asarray(receipt['updated_base_covariance'],float)
        T=np.asarray(receipt['estimated_world_T_camera'],float)
        if p.shape!=(3,) or C.shape!=(3,3) or T.shape!=(4,4) or not np.isfinite(np.r_[p,C.ravel(),T.ravel()]).all():
            continue
        if np.min(np.linalg.eigvalsh(C))<=0 or receipt['held_p90_mm']>4:
            continue
        std=np.sqrt(np.diag(C))
        if max(std[:2])>.025 or std[2]>.02:
            continue
        distance=float(np.linalg.norm(base[:2]-p[:2]))
        yaw=float(abs((base[2]-p[2]+np.pi)%(2*np.pi)-np.pi))
        order=distance+.5*yaw+.05*receipt['held_p90_mm']
        candidates.append(dict(frame=i,base_target=p.tolist(),camera_target=T.tolist(),distance_m=distance,
                               yaw_change_rad=yaw,held_p90_mm=receipt['held_p90_mm'],recorded_std=std.tolist(),
                               order=order,depth_sha256=receipt['depth_sha256'],
                               qualification='Recorded accepted target only; independent fresh measurement required'))
    candidates.sort(key=lambda r:(r['order'],r['frame']))
    return candidates[:limit]
