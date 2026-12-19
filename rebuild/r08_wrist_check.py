"""Online physics-only CPU probes of the actual launched native optical directions."""
import numpy as np
from .r08_wrist_mjwarp import Exposure as GPU
from .r08_optical import Exposure as CPU


class CheckedExposure(GPU):
    """No probe substitutes for a return or changes a retained point."""
    def _tracer(self):
        trace=super()._tracer()
        probe=CPU._tracer(self)
        self.batches=[]

        def compare(origin,directions):
            measured=trace(origin,directions)
            # Stratified indices, independent of ranges, hits and support.
            n=len(directions)
            selected=np.floor((np.arange(16)+.5)*n/16).astype(int) if n>=16 else np.arange(n)
            check=probe(origin,directions[selected])
            check[check>3.4]=-1.
            got=measured[selected]
            if not np.isfinite(got).all() or not np.isfinite(check).all():
                raise RuntimeError('Nonfinite optical cross-check')
            common=(check>0)&(got>0)
            error=np.abs(check[common]-got[common])*1000.
            self.batches.append((n,len(got),int(common.sum()),int(np.sum((check>0)!=(got>0))),error))
            return measured
        return compare

    def full(self):
        image,ledger=super().full()
        n,s,c,d=map(int,np.sum([b[:4] for b in self.batches],axis=0))
        differences=np.concatenate([b[4] for b in self.batches])
        if n!=ledger['ray_count'] or len(differences)!=c:
            raise ValueError('Inconsistent GPU probe count')
        ledger['crosscheck']=dict(reference='mujoco.mj_multiRay',policy='16 deterministic stratum centers per nonempty batch',
            batches=len(self.batches),rays=n,probes=s,common_hits=c,hit_disagreements=d,
            common_hit_quantiles_mm=np.quantile(differences,[.50,.95,.99,1.]).tolist() if c else [],
            over_projector_tolerance=int((differences>.25).sum()),substitutions=0)
        return image,ledger
