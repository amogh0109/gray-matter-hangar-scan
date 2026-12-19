"""CPU-only checks using saved measurements. No acquisition or reference-driven poses."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import numpy as np

if __package__:
    from . import stream_eval as se
else:
    import stream_eval as se
from stream_provenance import native_records,native_grid

HERE=Path(__file__).resolve().parent
SOURCE=HERE.parent/'.rebuild-runs/155f69121819805c84df91cf'
MESH=HERE.parent/'public/models/b787_10.stl'


class MetadataChecks(unittest.TestCase):
    def test_unsigned_grid(self):
        # Wire-format boundary only. No proposed device, synthetic return or score.
        cols,rows=80000,34000
        ix=np.array([2**31-1,2**31,cols*rows-1],dtype='<u4')
        i,j=np.divmod(ix,rows)
        np.testing.assert_array_equal(i.astype(np.int64)*rows+j,ix)
        with TemporaryDirectory() as tmp:
            root=Path(tmp).resolve()
            file=root/'angles.npz'
            np.savez(file,azimuth=np.linspace(0,2*np.pi,cols,endpoint=False),
                     elevation=np.linspace(-1.,1.,rows))
            fmt=dict(columns=cols,rows=rows,angles_file=file.name,angles_sha256=se.sha(file),
                     range_m=[1,10])
            run=dict(model='schema-test',evidence_format=fmt,
                     acquisition=dict(physical_grid=[cols,rows],rays_per_station=cols*rows,stride=1))
            a,e,limits=native_grid(root,run)
            self.assertEqual([len(a),len(e),limits],[cols,rows,[1,10]])
            fmt['angles_sha256']='changed'
            with self.assertRaisesRegex(ValueError,'digest'):
                native_grid(root,run)
            fmt['rows']*=2
            with self.assertRaisesRegex(ValueError,'unsigned'):
                native_grid(root,run)


@unittest.skipUnless((SOURCE/'summary.json').exists(),'Requires saved measured 1/16 fixture')
class StreamingChecks(unittest.TestCase):
    def test_identity(self):
        scored=se.score_run(SOURCE,MESH,size=129733,workers=1)
        for key,name in [('fixed','scan.ply'),('merged','merged.ply')]:
            ref=se.evaluate.evaluate(SOURCE/name,MESH,None,1000000,42)
            self.assertEqual(scored[key]['coverage'],ref['coverage'])
            for field,value in ref['points'].items():
                self.assertAlmostEqual(scored[key]['points'][field],value,places=9)

    def test_chunk_manifest_and_corruption(self):
        with TemporaryDirectory() as tmp:
            out=Path(tmp)
            fixed=[]
            for i,p in enumerate(se.blocks(SOURCE/'scan.ply',211111)):
                file=out/f'part-{i}.bin'
                p.tofile(file)
                fixed.append(dict(file=file.name,points=len(p),sha256=se.sha(file)))
            manifest=out/'cloud_manifest.json'
            manifest.write_text(json.dumps(dict(fixed=fixed)))
            result=se.score_run(out,MESH,size=177777,workers=1,verify=False)
            self.assertEqual([x['hits'] for x in result['fixed']['coverage'].values()],[8160,921074])
            with (out/fixed[0]['file']).open('ab') as f:
                f.write(b'x')
            with self.assertRaisesRegex(ValueError,'SHA-256'):
                se.score_run(out,MESH,size=50000,workers=1,verify=False)

    def test_wire_format(self):
        # Repack actual measured pairs to check byte layout and rejection of truncation.
        with np.load(SOURCE/'evidence/S01.npz',allow_pickle=False) as ev:
            ids=ev['selected']
            ranges=ev['ranges'].ravel()[ids]
        with TemporaryDirectory() as tmp:
            path=Path(tmp)/'wire.bin'
            rec=np.empty(len(ids),dtype=[('i','<u4'),('z','<f4')])
            rec['i'],rec['z']=ids,ranges
            rec.tofile(path)
            blocks=list(native_records(path,len(ids)))
            np.testing.assert_array_equal(np.concatenate([a for a,b in blocks]),ids)
            np.testing.assert_array_equal(np.concatenate([b for a,b in blocks]),ranges)
            with self.assertRaisesRegex(ValueError,'count'):
                list(native_records(path,len(ids)+1))


if __name__=='__main__':
    unittest.main()
