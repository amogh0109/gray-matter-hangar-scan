"""Read-only HTTP acceptance check of the loopback replay. Never copies a cloud to disk."""
import argparse
import hashlib
import time
import json
import urllib.request as u
import struct
from .merged_stream import header

def check(port,full=False):
    if not __debug__:
        raise RuntimeError('Run acceptance checks without -O')
    url=f'http://127.0.0.1:{int(port)}'
    class LocalOnly(u.HTTPRedirectHandler):
        def redirect_request(self,*args):
            raise RuntimeError('Unexpected redirect')
    connect=u.build_opener(u.ProxyHandler({}),LocalOnly).open
    def get(path,code=200,**headers):
        try: x=connect(u.Request(url+path,headers=headers),timeout=55)
        except u.HTTPError as e: x=e
        with x:
            assert x.code==code,(path,x.code,code)
            if int(x.headers.get('Content-Length',0))>200_000_000:
                raise ValueError('Unexpected unbounded response')
            data=x.read()
            if code==206:
                assert int(x.headers.get('Content-Length'))==len(data)
            return data,x.headers
    def span(path,start,end,sha):
        b,h=get(path,206,Range=f'bytes={start}-{end}')
        assert h['ETag'].strip('"')==sha and len(b)==end-start+1
        assert h['Content-Range'].startswith(f'bytes {start}-{end}/')
        return b
    def meta(path): return json.loads(get('/'+path)[0])
    assert not meta('status')['pending']
    s=meta('summary.json')
    r=meta('mission-result.json')
    m=meta('motion.json')
    f=meta('fusion.json')
    assert s['points']==r['merged']==f['merged_points']
    p,_=get('/model')
    n=struct.unpack('<I',p[:4])[0]
    j=json.loads(p[4:4+n])
    assert j['total']==r['merged'] and len(j['exposures'])==r['exposures']
    print(j['total'],j['wrist'],len(j['track']),len(j['routes']),len(j['exposures']),len(p))
    for i in range(len(j['exposures'])):
        assert len(get(f'/depth/{i}')[0])==612*512*4
    h=header(r['merged'])
    n=len(h)+12*f['fixed_points']
    l=s['merged_bytes']
    assert l==len(h)+12*r['merged']
    merged=lambda i,k:span('/merged.ply',i,k,s['merged_sha256'])
    assert merged(0,len(h)-1)==h
    a,b=[span('/'+file,0,min(255,12*f['mobile_points']+len(header(f['mobile_points']))-1) if file=='mobile.ply' else 255,s['files'][file]) for file in ('scan.ply','mobile.ply')]
    a0=a.index(b'end_header\n')+11
    b0=b.index(b'end_header\n')+11
    assert a[a0:a0+48]==merged(len(h),len(h)+47)
    e=a0+12*f['fixed_points']
    if f['mobile_points']>=4: assert merged(n-48,n+47)==span('/scan.ply',e-48,e-1,s['files']['scan.ply'])+b[b0:b0+48]
    k=b0+12*f['mobile_points']
    if f['mobile_points']>=4: assert merged(l-48,l-1)==span('/mobile.ply',k-48,k-1,s['files']['mobile.ply'])
    get('/merged.ply',416,Range=f'bytes={l}-')
    get('/status',403,Host='invalid.local')
    get('/status',403,**{'Sec-Fetch-Site':'cross-site'})
    get('/../AGENTS.md',404)
    print('Passed HTTP model, depth, logs, header, first, seam, tail, ETag, range, host, site, traversal.',l,s['merged_sha256'])
    if full:
        sha=hashlib.sha256()
        start=time.monotonic()
        total=0
        with connect(url+'/merged.ply',timeout=120) as stream:
            assert stream.status==200 and int(stream.headers['Content-Length'])==l
            while block:=stream.read(2**20):
                sha.update(block)
                total+=len(block)
                if total%(2**30)==0:
                    print('Received',total,flush=True)
        assert total==l and sha.hexdigest()==s['merged_sha256']
        print('Verified complete HTTP stream',total,sha.hexdigest(),round(time.monotonic()-start,2))

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port',type=int)
    parser.add_argument('--full',action='store_true',help='Read and verify the entire PLY in bounded memory')
    args=parser.parse_args()
    check(args.port,args.full)
