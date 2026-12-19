"""Small read-only station prefixes from the current run. No simulator or evaluator."""
import hashlib
import json
import os
from pathlib import Path
import tempfile
import unittest
import shutil
from unittest.mock import patch

import numpy as np
from . import r08_compact as compact, r08_compact_bridge as bridge
from . import r08_plan as plan
from .r08_fixed import header
from .r08_capture import digest, save
from .r08_registration import Reference, ReferenceBuilder
from . import r08_pixels as pixels


@unittest.skipUnless(os.getenv('R08_SEALED_STATIONS'),'Need closed S01/S03 receipts')
class Contract(unittest.TestCase):
    def test_compact_index_and_read(self):
        self.transport(False)

    @unittest.skipUnless(os.getenv('R08_CLOSED_FRAME'),'Need measured closed MR130 record')
    def test_measured_cross_volume(self):
        self.transport(True)

    def transport(self,indexed):
        source=Path(os.environ['R08_SEALED_STATIONS'])
        if indexed:
            for folder in (pixels.PRIMARY,pixels.SECONDARY):
                self.assertGreater(shutil.disk_usage(folder).free,pixels.FLOOR+150_000_000)
        with tempfile.TemporaryDirectory(prefix='lab08-test-',dir=pixels.PRIMARY if indexed else None) as directory:
            job=Path(directory)
            out=job/'combined'
            out.mkdir()
            logs=[]
            spans=[]
            parts=[]
            for seq,sid in enumerate((1,3)):
                src=json.loads((source/f'S{sid:02}.json').read_bytes())
                folder=job/f'pass{seq}'
                (folder/'evidence').mkdir(parents=True)
                target=folder/src['retained']
                with compact.retained_path(source,src).open('rb') as f:
                    target.write_bytes(f.read(8192*8))
                with np.load(source/src['evidence']) as z:
                    np.savez(folder/src['evidence'],**{k:z[k] for k in ['origin','rotation','full_azimuth','full_elevation']})
                src['fit']['measurement_sha256']=digest(folder/src['evidence'])
                src.update(offset=seq*8192,points=8192,secondary=False,measured_sha256=digest(target))
                p=compact._projection(folder,src)(np.fromfile(target,dtype=compact.EVIDENCE))
                src['xyz_sha256']=hashlib.sha256(p).hexdigest()
                logs.append(dict(sequence=seq,stations=[src]))
                spans.append(src)
                parts.append(p)
            meta=dict(compact=True,passes=logs,points=16384)
            if indexed:
                root=Path(os.environ['R08_CLOSED_FRAME'])
                original=json.loads((root/'run.json').read_bytes())
                meta.update(stations=original['stations'],acquisition=original['acquisition'])
            save(out/'run.json',meta)
            physical=job/'comparison.ply'
            physical.write_bytes(header(16384)+np.concatenate(parts).tobytes())
            support=np.ones(plan.SHAPE,bool)
            a=plan.measure(physical,spans,support)
            builder=ReferenceBuilder(out)
            b=plan.measure(out/'scan.ply',spans,support,compact=True,
                           observe_block=lambda _,tile:builder.add(tile))
            live=builder.finish()
            live.validate(out)
            for key in a:
                np.testing.assert_array_equal(a[key],b[key])
            np.testing.assert_array_equal(compact.take_xyz(out,b['rows']),b['xyz'])
            reference=Reference(out/'scan.ply')
            self.assertEqual(live.sha,reference.sha)
            np.testing.assert_array_equal(live.index,reference.index)
            for name in ('motion.json','mobile-physics-seating.json'):
                (out/name).write_bytes(b'{}')
            if indexed:
                # Only this test's own freshly created scratch folder is cleaned up.
                other=pixels.SECONDARY/job.name
                other.mkdir()
                self.addCleanup(shutil.rmtree,other)
                from .r08_sensor import MR130
                from .r08_robot import build
                from .r08_mount import attach
                model,data=build(tool=attach,driven=True)
                writer=MR130(model,data,out,reference=live,indexed=True)
                paired=pixels.paired(out)
                x=json.loads((root/'mr130/00000.json').read_bytes())
                # Storage only. Reuse a measured image and its recorded gate
                # instead of firing the camera or fitting against the 16k prefix.
                z,_=pixels.measured(root,0,x)
                pose=np.array(x['estimated_world_T_camera'])
                with patch.object(writer.camera,'full',return_value=(z,{'valid':x['valid']})), \
                     patch('rebuild.r08_sensor.align',return_value=(pose,{'accepted':x['accepted']})):
                    rec=writer.capture(x['t'],np.array(x['prior']),x['settled_s'],
                                       x['uncertainty_m'],x['uncertainty_rad'])
                for key in ('points','depth_sha256','pixels_sha256','xyz_sha256'):
                    self.assertEqual(rec[key],x[key])
                self.assertEqual(rec['pixel_volume'],'paired')
                count=x['points']
                src=root/('mobile.ply' if (root/'mobile.ply').exists() else 'mobile.ply.part')
                with src.open('rb') as f:
                    f.seek(len(header(0)))
                    body=f.read(count*12)
                self.assertEqual(hashlib.sha256(body).hexdigest(),x['xyz_sha256'])
                fusion=writer.close(merge=False)
                self.assertEqual(fusion['mobile_storage'],pixels.MODE)
                self.assertEqual(fusion['sha256']['mobile.ply'],hashlib.sha256(header(count)+body).hexdigest())
                self.assertEqual(pixels.mobile_path(out).digest(),fusion['sha256']['mobile.ply'])
            else:
                (out/'mobile.ply').write_bytes(header(16)+parts[1][:16].tobytes())
                (out/'fusion.json').write_bytes(b'{}')
                fusion=dict(fixed_points=16384,mobile_points=16,merged_points=16400,
                            sha256={'scan.ply':reference.sha,'mobile.ply':digest(out/'mobile.ply')})
            bridge.seal(out,fusion)
            for plus in [True,False]:
                if indexed and plus:
                    expected=compact.header(16384+count)+np.concatenate(parts).tobytes()+body
                else:
                    expected=b''.join(compact.iter_ply(out,mobile=plus))
                stream=bridge.Cloud(out,mobile=plus)
                self.assertEqual(stream.digest,hashlib.sha256(expected).hexdigest())
                with stream.open() as f:
                    for k in [len(expected)-9,0,142+12*8192-30,len(expected)-220,len(compact.header(16384))+12*16384-38]:
                        f.seek(k)
                        self.assertEqual(f.read(120),expected[k:k+120])
                    f.seek(0)
                    self.assertEqual(f.read(),expected)
            self.assertFalse((out/'scan.ply').exists())
            self.assertFalse((out/'merged.ply').exists())
            if indexed:
                self.assertFalse((out/'mobile.ply').exists())
                # Bind an ephemeral loopback port for an actual range transfer.
                # The test never exposes either source job or starts the simulator.
                import threading,urllib.request
                from .r08_web import Local,ThreadingHTTPServer
                save(job/'mission-result.json',dict(test='transport'))
                with ThreadingHTTPServer(('127.0.0.1',0),Local) as server:
                    server.job=job
                    server.root=None
                    worker=threading.Thread(target=server.serve_forever,daemon=True)
                    worker.start()
                    try:
                        client=urllib.request.build_opener(urllib.request.ProxyHandler({}))
                        url=f'http://127.0.0.1:{server.server_port}'
                        for key,data in [('mobile.ply',header(count)+body),
                                         ('merged.ply',compact.header(16384+count)+np.concatenate(parts).tobytes()+body)]:
                            with client.open(url+'/'+key,timeout=15) as response:
                                self.assertEqual(response.status,200)
                                self.assertEqual(hashlib.file_digest(response,'sha256').hexdigest(),hashlib.sha256(data).hexdigest())
                            pos=len(data)-len(body)-34
                            req=urllib.request.Request(url+'/'+key,headers={'Range':f'bytes={pos}-{pos+89}'})
                            with client.open(req,timeout=15) as response:
                                self.assertEqual(response.status,206)
                                self.assertEqual(response.read(),data[pos:pos+90])
                        with client.open(url+'/depth/0',timeout=15) as response:
                            self.assertEqual(response.read(),z[::4,::4].tobytes())
                    finally:
                        server.shutdown()
                        worker.join()
                with (paired/x['pixels']).open('r+b') as f:
                    f.write(b'X')
                with self.assertRaises(ValueError),bridge.Cloud(out).open() as f:
                    f.seek(-16,2)
                    f.read()
            x=np.fromfile(target,dtype=compact.EVIDENCE)
            x['range_m'][1]+=.01
            x.tofile(target)
            with self.assertRaises(OSError),stream.open() as f:
                f.read()
