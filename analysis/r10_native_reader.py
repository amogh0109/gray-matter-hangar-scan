"""Independent lossless native compressed record decoder for the offline scorer."""
import hashlib
import json
from pathlib import Path
import zlib
import numpy as np
from .stream_eval import check,sha
from .stream_pipeline import WIRE

MODE='r10-native-delta-xor-zlib-v1'


def blocks(span,chunk=500000):
    path=Path(span['raw_path'])
    if span.get('storage')!=MODE:
        with path.open('rb') as f:
            for j in range(0,span['points'],chunk):
                n=min(chunk,span['points']-j)
                a=np.fromfile(f,WIRE,count=n)
                check(len(a)==n,'Incomplete native raw records')
                yield a
            check(not f.read(1),'Extra native records')
        return
    index=Path(span['record_index'])
    check(sha(index)==span['record_index_sha256'] and sha(path)==span['encoded_sha256'],
          'Changed compressed native record source')
    table=json.loads(index.read_bytes())
    check(table['rows']==span['points'] and table['mode']==MODE and table['raw_sha256']==span['raw_sha256'],
          'Changed compressed native receipt')
    row=pos=0
    with path.open('rb') as f:
        for b in table['blocks']:
            n=b['rows']
            check(b['start']==row and b['offset']==pos and 0<n<=500000,'Bad compressed block')
            decoder=zlib.decompressobj()
            payload=decoder.decompress(f.read(b['length']),n*8+1)
            check(len(payload)==n*8 and decoder.eof and not decoder.unused_data
                  and not decoder.unconsumed_tail,'Corrupt compressed block')
            planes=np.frombuffer(payload,'u1').reshape(8,n)
            words=np.ascontiguousarray(planes.T).view('<u4').reshape(n,2)
            words[:,0]=np.cumsum(words[:,0],dtype=np.uint32)
            words[:,1]=np.bitwise_xor.accumulate(words[:,1])
            a=words.view(WIRE).reshape(-1)
            check(hashlib.sha256(a).hexdigest()==b['raw_sha256'] and
                  int(a['index'][0])==b['first'] and int(a['index'][-1])==b['last'],'Decoded block differs')
            row+=n;pos+=b['length']
            yield a
        check(row==span['points'] and not f.read(1),'Incomplete compressed record stream')
