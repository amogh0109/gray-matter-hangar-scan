"""Merge S09 into existing eight-station results without changing the sample set."""
import json
import shutil
import numpy as np
from fixed_eval import SRC, DEST, N, measure, reference_samples
from experiment_log import fixed_record

def append_ply(base, output, extra, points):
    with base.open('rb') as f, output.open('wb') as out, extra.open('rb') as g:
        header = f.read(512).split(b'end_header\n',1)[0]+b'end_header\n'
        f.seek(len(header))
        count = int(header.split(b'element vertex ')[1].splitlines()[0])
        assert base.stat().st_size==len(header)+count*12 and extra.stat().st_size==points*12
        out.write(header.replace(f'element vertex {count}'.encode(),f'element vertex {count+points}'.encode()))
        shutil.copyfileobj(f,out,2**20)
        shutil.copyfileobj(g,out,2**20)

def main():
    vertices,faces,surface,area = reference_samples()
    for res in ('','refined'):
        source = SRC.parent/'roof'/res
        meta = json.loads((source/'station.json').read_text())
        s = meta['station']
        nearest = measure(source/'9.bin',s,vertices,faces,surface)
        extra = np.stack((nearest<=.003,nearest<=.1)).astype('<u2') << 8
        for placement in ('raised',''):
            base = DEST/placement/res
            out = base/'roof'
            out.mkdir(exist_ok=True)
            data = json.loads((base/'results.json').read_text())
            assert all(data[k]==meta[k] for k in ['cols','rows','seed'])
            assert data['samples']==N and data['area']==area and len(data['stations'])==8
            with (base/'map.bin').open('rb') as f:
                saved = np.fromfile(f,'<f4',count=3*N).reshape(N,3)
                assert np.array_equal(saved,surface.astype('<f4'))
                masks = np.fromfile(f,'u1').reshape(2,N) | extra
            assert not np.any(masks[0] & ~masks[1])
            assert data['hits3']==np.count_nonzero(masks[0]&255)
            data['stations'].append(s)
            data.update(hits3=int(np.count_nonzero(masks[0])),hits100=int(np.count_nonzero(masks[1])))
            print(str(out),data['hits3']/10000,'% within 3 mm',flush=True)
            with (out/'map.bin').open('wb') as f:
                saved.tofile(f)
                masks.astype('<u2').tofile(f)
            append_ply(base/'scan.ply',out/'scan.ply',source/'9.bin',s['points'])
            (out/'results.json').write_text(json.dumps(data,allow_nan=False))
            fixed_record(out,data)

if __name__=='__main__':
    main()
