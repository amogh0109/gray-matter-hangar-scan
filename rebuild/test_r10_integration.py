"""Bounded CPU contracts using actual selected native rows from sealed inputs."""
import hashlib
import http.client
from http.server import ThreadingHTTPServer
import json
import os
from pathlib import Path
from types import SimpleNamespace
import tempfile
import threading
import unittest
from unittest.mock import patch
import numpy as np

from .r08_capture import digest,save
from .r08_compact import EVIDENCE,_projection
from .r08_fixed import header as mobile_header
from .merged_stream import header
from .r10_runner import staged_manifest
from .r10_evidence import iter_xyz,take_xyz
from .r10_index import build
from .r10_export import Cloud,seal
from .r10_power import stock,begin,remaining,debit
from .r10_native_store import Writer,Records,encode,decode


class Energy(unittest.TestCase):
    def test_stock_two_surveys_cannot_add_independent_coarse(self):
        ledger=begin(2,stock())
        self.assertAlmostEqual(remaining(ledger,1),13.7684210526,places=4)
        with self.assertRaises(ValueError):
            debit(ledger,[{'sid':1}],58,4)
        single=begin(1,stock())
        changed=debit(single,[{'sid':1},{'sid':1}],58,4)
        self.assertEqual(changed['head_seconds']['1'],3312)
        self.assertEqual(changed['head_seconds']['3'],3246)


class Upload(unittest.TestCase):
    def test_loopback_admission_and_same_worker_handoff(self):
        from .r10_web import Service
        with tempfile.TemporaryDirectory(prefix='r10-upload-contract-') as directory:
            root=Path(directory)
            with ThreadingHTTPServer(('127.0.0.1',0),Service) as server:
                server.out=None;server.cache=None;server.allow_upload=True
                server.surveys=2;server.windows=32;server.power_profile=None
                server.gate=threading.Lock();server.note='Awaiting STL'
                worker=threading.Thread(target=server.serve_forever)
                worker.start()
                origin=f'http://127.0.0.1:{server.server_port}'
                def post(body,request_origin=origin):
                    conn=http.client.HTTPConnection('127.0.0.1',server.server_port,timeout=5)
                    try:
                        conn.request('POST','/new',body,{'Origin':request_origin})
                        response=conn.getresponse()
                        return response.status,json.loads(response.read())
                    finally:conn.close()
                try:
                    with patch('rebuild.r10_web.PRIMARY',root),\
                         patch('rebuild.r10_web.fresh_admission') as admission,\
                         patch('rebuild.r10_web.shutil.disk_usage',return_value=SimpleNamespace(free=11<<30)) as capacity,\
                         patch.object(Service,'start_worker',autospec=True) as launch:
                        self.assertEqual(post(b'0'*84,'http://unrelated.invalid')[0],403)
                        self.assertEqual(post(b'0'*83)[0],413)
                        status,body=post(b'0'*84)
                        self.assertEqual(status,409)
                        self.assertIn('Two surveys',body['message'])
                        self.assertEqual(list(root.iterdir()),[])
                        launch.assert_not_called();admission.assert_not_called()
                        server.surveys=1
                        fixture=bytes(range(84))
                        capacity.return_value=SimpleNamespace(free=8<<30)
                        status,body=post(fixture)
                        self.assertEqual(status,409)
                        self.assertIn('storage reserve',body['message'])
                        self.assertEqual(list(root.iterdir()),[])
                        capacity.return_value=SimpleNamespace(free=11<<30)
                        self.assertEqual(post(fixture)[0],202)
                        _,source,job=launch.call_args.args
                        self.assertEqual(source.read_bytes(),fixture)
                        self.assertEqual(source.stem,job.name)
                        self.assertEqual(admission.call_args.args[:3],(job,32,1))
                        self.assertEqual(post(fixture)[0],409)
                        self.assertIsNone(server.out)  # No fabricated completed result.
                finally:
                    if server.gate.locked():server.gate.release()
                    server.shutdown();worker.join()


@unittest.skipUnless(os.getenv('R10_BASE'),'Need sealed fixed and adaptive native evidence')
class Measured(unittest.TestCase):
    def test_augmented_index_and_export(self):
        base=Path(os.environ['R10_BASE'])
        details=[Path(p) for p in os.environ['R10_DETAIL'].split(os.pathsep)]
        source=Path('public/models/b787_10.stl')
        full=staged_manifest(base,details,source)
        first=next(s for s in full['spans'] if s['offset']<=759751497<s['offset']+s['points'])
        detail=next(s for s in reversed(full['spans']) if s['kind']=='window' and s['points']>=8192)
        with tempfile.TemporaryDirectory(prefix='r10-contract-') as directory:
            out=Path(directory)
            fixed=out/'fixed'
            motion=out/'motion'
            fixed.mkdir();motion.mkdir()
            spans=[]
            payload=[]
            offset=0
            for i,source_span in enumerate((first,detail)):
                n=8192
                start=(max(0,759751497-source_span['offset']-4096) if i==0 else source_span['points']-n)
                mm=np.memmap(source_span['raw_path'],mode='r',dtype=EVIDENCE)
                raw=mm[start:start+n].copy()
                del mm
                path=out/f'fixture-{i}.bin'
                storage={}
                if i==0:
                    writer=Writer(path,lambda *_:None)
                    writer.append(raw)
                    storage=writer.close()
                    np.testing.assert_array_equal(decode(encode(raw),len(raw)),raw)
                else:
                    path.write_bytes(raw.tobytes())
                emit=_projection(Path(source_span.get('calibration_stage',source_span['stage'])),source_span)
                xyz=emit(raw)
                payload.append(xyz)
                s=dict(source_span,raw_path=str(path),offset=offset,points=len(xyz),
                       raw_sha256=hashlib.sha256(raw).hexdigest(),xyz_sha256=hashlib.sha256(xyz).hexdigest())
                s.update(storage)
                if i==0:
                    with Records(s) as records:
                        np.testing.assert_array_equal(records.slice(0,len(raw)),raw)
                        intervals=np.array([[int(raw['ray_index'][1]),int(raw['ray_index'][10])+1],
                                            [int(raw['ray_index'][30]),int(raw['ray_index'][41])+1]])
                        groups=records.grouped_windows(intervals,np.array([0,1]),2)
                        np.testing.assert_array_equal(groups[0],raw[1:11])
                        np.testing.assert_array_equal(groups[1],raw[30:42])
                    print('Exact compressed native prefix',raw.nbytes,'stored',path.stat().st_size)
                spans.append(s)
                offset+=len(xyz)
            manifest=dict(full,spans=spans,points=offset,fixture_only=True)
            save(fixed/'run.json',manifest)
            expected=np.concatenate(payload)
            np.testing.assert_array_equal(take_xyz(manifest,[0,offset-1]),expected[[0,-1]])
            np.testing.assert_array_equal(np.concatenate([p for _,p,_ in iter_xyz(manifest)]),expected)
            with np.load(base/'clearance.npz',allow_pickle=False) as clear:
                support=(clear['clear'],[])
            # The official survey support map was previously verified; no new
            # scans or model execution needed for this transport/index fixture.
            with patch('rebuild.r10_index.support',return_value=support):
                reference,patches,sample,rows=build(manifest,fixed,lambda _:None)
            np.testing.assert_array_equal(take_xyz(manifest,patches['rows']),patches['xyz'])
            self.assertEqual(reference.n,offset)
            save(motion/'request.json',dict(fixed_sha256=digest(fixed/'run.json'),
                         fixed_index_sha256=digest(fixed/'fixed-index.json')))
            save(motion/'fusion.json',dict(fixed_points=offset,mobile_points=0,merged_points=offset,
                 frames=[],sha256={'scan.ply':reference.sha,'mobile.ply':hashlib.sha256(mobile_header(0)).hexdigest()}))
            save(motion/'motion.json',dict(fixture=True))
            cloud=Cloud(out)
            data=header(offset)+expected.tobytes()
            with cloud.open() as f:
                self.assertEqual(f.read(),data)
                for at in (0,len(header(offset))+8192*12-25,len(data)-48):
                    f.seek(at)
                    self.assertEqual(f.read(80),data[at:at+80])
            result=seal(out)
            self.assertEqual(result['merged_sha256'],hashlib.sha256(data).hexdigest())


if __name__=='__main__':
    unittest.main()
