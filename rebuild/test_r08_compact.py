"""Read-only bounded replay of small prefixes from completed R08 station receipts."""
from pathlib import Path
import json
import os
import tempfile
import unittest
import hashlib
import numpy as np

from .r08_sensor import MR130, digest
from .r08_registration import Reference,ReferenceBuilder
from .test_r08_sensor import bench
from . import r08_compact as compact


@unittest.skipUnless(os.environ.get('R08_SEALED_STATIONS'),'provide path to two closed station receipts')
class Replay(unittest.TestCase):
    def test_registered_stream(self):
        source=Path(os.environ['R08_SEALED_STATIONS'])
        with tempfile.TemporaryDirectory() as tmp:
            job=Path(tmp)
            out=job/'combined'
            out.mkdir()
            spans=[]
            expected=[]
            for seq,sid in enumerate((1,3)):
                # Test only: two sealed prefixes under separate temporary span directories.
                root=job/f'pass{seq}'
                (root/'evidence').mkdir(parents=True)
                row=json.loads((source/f'S{sid:02}.json').read_bytes())
                with compact.retained_path(source,row).open('rb') as f:
                    sample=f.read(4096*8)
                with np.load(source/row['evidence']) as q:
                    np.savez(root/row['evidence'],**{k:q[k] for k in
                        ('origin','rotation','full_azimuth','full_elevation')})
                row.update(points=4096,offset=seq*4096,secondary=False)
                row['fit']['measurement_sha256']=digest(root/row['evidence'])
                target=root/row['retained']
                target.write_bytes(sample)
                data=compact._projection(root,row)(np.frombuffer(sample,compact.EVIDENCE))
                row.update(measured_sha256=digest(target),xyz_sha256=hashlib.sha256(data).hexdigest())
                expected.append(data)
                spans.append(dict(sequence=seq,stations=[row]))
            expected=np.concatenate(expected)
            (out/'run.json').write_text(json.dumps(dict(compact=True,passes=spans,stations=[],
                                                        points=len(expected))))
            fixed=compact.header(len(expected))+expected.tobytes()
            self.assertEqual(b''.join(compact.iter_ply(out)),fixed)
            rows=[8191,4095,4096,22,22,5]
            np.testing.assert_array_equal(compact.take_xyz(out,rows),expected[rows])
            np.testing.assert_array_equal(np.concatenate(list(compact.iter_xyz(out,53))),expected)
            builder=ReferenceBuilder(out)
            with self.assertRaises(ValueError):
                builder.finish()
            for tile in compact.iter_xyz(out,chunk=127):
                builder.add(tile)
            reference=builder.finish()
            baseline=Reference(out/'scan.ply')
            np.testing.assert_array_equal(reference.index,baseline.index)
            self.assertEqual(reference.sha,baseline.sha)
            tampered=ReferenceBuilder(out)
            data=expected[:4096].copy()
            data[5,0]+=1
            with self.assertRaises(ValueError):
                tampered.add(data)
            scanner=MR130(*bench(1.3),out,reference=reference)
            result=scanner.close(merge=False)
            self.assertEqual(result['sha256']['scan.ply'],hashlib.sha256(fixed).hexdigest())
            self.assertFalse((out/'scan.ply').exists())
            self.assertEqual(b''.join(compact.iter_ply(out,mobile=True)),fixed)
            reference.sha='altered'
            with self.assertRaises(ValueError):
                reference.validate(out)
            target.write_bytes(sample[:-8])
            with self.assertRaises(ValueError):
                Reference(out/'scan.ply')


if __name__=='__main__':
    unittest.main()
