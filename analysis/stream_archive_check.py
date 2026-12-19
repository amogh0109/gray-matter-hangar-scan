"""Audit only. Recreate split stream from archived components without writing to a release."""
import argparse
import hashlib
import json
from pathlib import Path
import time
from unittest.mock import patch

from . import stream_delta as delta
from . import stream_eval as se
from rebuild import merged_stream as ms


def run(root,mesh,previous):
    start=time.perf_counter()
    root=root.resolve()
    old=se.read_json(previous)
    base=previous.parent/old['baseline']
    se.check(old['run']==root.name and base.parent==previous.parent and
             se.sha(base)==old['baseline_sha256'],'Wrong fixed audit')
    summary=se.read_json(root/'summary.json')
    se.check(se.sha(root/'summary.json')==old['provenance']['summary_sha256'],'Summary changed')
    for key,name in old['provenance']['summary_digest_checks'].items():
        se.check(summary[key+'_sha256']==se.sha(root/name),'Changed run data '+name)
    se.check(summary['merged_sha256']==old['sha256']['merged.ply'],'Different archived merge')
    index=ms.build(root)
    cloud=ms.Cloud(root,index)
    se.check(cloud.digest==summary['merged_sha256'] and cloud.size==(root/'merged.ply').stat().st_size,
             'Different physical and streamed bytes')
    print('Index verified',cloud.size,len(index),cloud.digest,flush=True)
    # This original release predates the storage marker. Substitute the in-memory
    # storage object for this comparison only. All scoring and hash checks run.
    with patch.object(se,'merged_output',return_value=cloud) as lookup:
        result=delta.pair(root,mesh,base)
        lookup.assert_called_once_with(root)
    equal=['fixed','merged','sha256','mesh_sha256','xyz_sha256','gain','mobile_point_errors',
           'retention','motion']
    for key in equal:
        se.check(result[key]==old[key],'Result changed '+key)
    se.check(result['provenance']['sample_xyz_f64le_sha256']==
             old['provenance']['sample_xyz_f64le_sha256'],'Changed sample positions')
    return dict(run=root.name,archive_audit=previous.name,archive_audit_sha256=se.sha(previous),
                index_sha256=hashlib.sha256(index).hexdigest(),index_bytes=len(index),
                merged_bytes=cloud.size,merged_sha256=cloud.digest,blocks=len(cloud.blocks),
                comparison=equal,fixed=result['fixed'],merged=result['merged'],gain=result['gain'],
                sample_sha256=result['provenance']['sample_xyz_f64le_sha256'],
                method='Memory-only merged_stream.Cloud built from original components. Fixed verified cache, '
                       'mobile reconstructed and scored. Checked all ordered merge bytes against archive digest.',
                source_sha256={p.name:se.sha(p) for p in (Path(ms.__file__),Path(se.__file__),
                    Path(delta.__file__),Path(__file__),Path(__file__).with_name('stream_storage.py'))},
                elapsed_s=round(time.perf_counter()-start,3))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for item in ('root','mesh','previous','receipt'):
        parser.add_argument(item,type=Path)
    args=parser.parse_args()
    if args.receipt.exists():
        raise FileExistsError(args.receipt)
    report=run(args.root,args.mesh,args.previous)
    with args.receipt.open('x') as f:
        json.dump(report,f,indent=2,allow_nan=False)
    se.check(se.read_json(args.receipt)==report,'Readback failed')
    print(report['merged'],report['elapsed_s'])
