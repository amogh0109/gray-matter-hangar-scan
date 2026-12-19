"""Offline color export of the independently assessed interrupted R11 cloud."""
import argparse
import hashlib
import json
import math
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path

import igl
import numpy as np
from scipy.spatial import cKDTree

from . import stream_eval as se
from rebuild.merged_stream import header
from rebuild.r10_evidence import iter_xyz
from rebuild.r09_store import frame_bytes


ROOT=Path(__file__).resolve().parents[1]


def digest(data):return hashlib.sha256(data).hexdigest()


def read(path):return json.loads(path.read_bytes())


def classification(best):return np.where(best<=.003,0,np.where(best<=.100,1,2)).astype('<u4')


def update(surface,order,sorted_values,best,p):
    """Exact same inclusive radius tests as the assessor, without redoing RMS.

    A return within 100 mm of a reference surface sample necessarily has
    distance to that surface <=100 mm. Excluding farther points cannot
    affect either coverage threshold. No scanner/planning use.
    """
    if not len(p):return
    lo=p.min(axis=0).astype(float)-.100001;hi=p.max(axis=0).astype(float)+.100001
    intervals=[]
    for j in range(3):
        left,right=np.searchsorted(sorted_values[:,j],[lo[j],hi[j]])
        intervals.append((right-left,j,left,right))
    _,axis,left,right=min(intervals)
    idx=order[left:right,axis];idx=idx[best[idx]>.003]
    for j in range(3):
        if j!=axis:
            q=surface[idx,j];idx=idx[(q>=lo[j])&(q<=hi[j])]
    if not len(idx):return
    tree=cKDTree(p,compact_nodes=False,balanced_tree=False,leafsize=32)
    for start in range(0,len(idx),100000):
        target=idx[start:start+100000]
        d=tree.query(surface[target],workers=1,distance_upper_bound=math.nextafter(.100,math.inf))[0]
        best[target]=np.minimum(best[target],d)


def export(job,reference,dest):
    assessment=read(job/'assessment.json');summary=read(job/'summary.json')
    manifest=read(job/'fixed/run.json');fusion=read(job/'motion/fusion.json')
    receipt=ROOT/'analysis/history'/assessment['independent_receipt']
    se.check(se.sha(receipt)==assessment['independent_receipt_sha256'] and
             assessment['merged_sha256']==summary['merged_sha256'] and
             se.sha(job/'fixed/run.json')==summary['fixed_sha256'] and
             se.sha(job/'motion/fusion.json')==summary['fusion_sha256'] and
             se.sha(reference)==assessment['reference_sha256'],'Changed assessed input')
    v,f=igl.read_triangle_mesh(str(reference));_,surface=se.reference(v,f)
    se.check(digest(surface)==assessment['sample_sha256'],'Changed evaluation surface')
    order=np.argsort(surface,axis=0);sorted_values=np.take_along_axis(surface,order,axis=0)
    best=np.full(len(surface),np.inf)
    merged=hashlib.sha256(header(fusion['merged_points']));fixed=hashlib.sha256(header(fusion['fixed_points']))
    count=0
    for offset,p,span in iter_xyz(manifest,chunk=2_000_000):
        se.check(offset==count,'Changed fixed span offset')
        count+=len(p);merged.update(p);fixed.update(p);update(surface,order,sorted_values,best,p)
        if count==span['offset']+span['points']:
            print('Coverage visualization verified',span['kind'],span['id'],count,flush=True)
    se.check(count==fusion['fixed_points'] and fixed.hexdigest()==fusion['sha256']['scan.ply'],'Changed logical fixed data')
    fixed_counts=np.bincount(classification(best),minlength=3).tolist()
    se.check([fixed_counts[0],sum(fixed_counts[:2])]==[assessment['fixed']['coverage'][k]['hits'] for k in ('3mm','100mm')],
             'Fixed color counts do not match independent assessment')
    for i,frame in enumerate(fusion['frames']):
        if not frame['points']:
            se.check(not frame['accepted'],'Empty accepted frame');continue
        se.check(frame['accepted'],'Rejected retained points')
        p=np.frombuffer(frame_bytes(job/'motion',i,frame),'<f4').reshape(-1,3)
        merged.update(p);count+=len(p);update(surface,order,sorted_values,best,p)
        print('Coverage visualization verified wrist',i,count,flush=True)
    classes=classification(best);counts=np.bincount(classes,minlength=3).tolist()
    se.check(count==summary['points'] and merged.hexdigest()==summary['merged_sha256'] and
             [counts[0],sum(counts[:2])]==[assessment['merged']['coverage'][k]['hits'] for k in ('3mm','100mm')],
             'Color counts or cloud hash do not match independent assessment')
    records=np.empty(len(surface),dtype=[('xyz','<f4',3),('class','<u4')]);records['xyz']=surface;records['class']=classes
    a,b,c=v[f].transpose(1,0,2);normals=np.cross(b-a,c-a)
    normals/=np.maximum(np.linalg.norm(normals,axis=1)[:,None],1e-15)
    cdf=np.cumsum(.5*igl.doublearea(v,f));rng=np.random.default_rng(42);lighting=np.empty((len(surface),3),np.int8)
    for start in range(0,len(surface),50000):
        end=min(start+50000,len(surface));pick,u,w=rng.random((end-start,3)).T
        idx=np.searchsorted(cdf,pick*cdf[-1],side='right');flip=u+w>1;u[flip]=1-u[flip];w[flip]=1-w[flip]
        coords=a[idx]+u[:,None]*(b[idx]-a[idx])+w[:,None]*(c[idx]-a[idx])
        se.check(np.array_equal(coords.astype('<f4'),records['xyz'][start:end]),'Lighting sample order')
        lighting[start:end]=np.rint(normals[idx]*127)
    meta=dict(run_id=job.name,counts=counts,sample_count=len(records),seed=42,cumulative_hits=[counts[0],sum(counts[:2])],
              labels=['Within 3 mm','Over 3 mm through 100 mm','Missed beyond 100 mm'],
              colors=['#22D3B0','#FFB32E','#FF386B'],record_bytes=16,
              role='Offline evaluation surface only; operator-interrupted R11, no planning use',
              sample_sha256=assessment['sample_sha256'],reference_sha256=assessment['reference_sha256'],
              merged_sha256=summary['merged_sha256'],assessment_receipt_sha256=se.sha(receipt),
              sha256=digest(records),lighting_sha256=digest(lighting),fixed_counts=fixed_counts)
    dest.mkdir()
    for name,data in (('surface.bin',records.tobytes()),('lighting.bin',lighting.tobytes()),('surface.json',json.dumps(meta,indent=2).encode())):
        with (dest/name).open('xb') as out:out.write(data)
    print(json.dumps(meta,indent=2),flush=True)


def serve(job,dest,port):
    assessment=read(job/'assessment.json');meta=read(dest/'surface.json')
    surface=(dest/'surface.bin').read_bytes();lighting=(dest/'lighting.bin').read_bytes()
    receipt=ROOT/'analysis/history'/assessment['independent_receipt']
    se.check(meta['run_id']==job.name and meta['sample_sha256']==assessment['sample_sha256'] and
             meta['merged_sha256']==assessment['merged_sha256'] and meta['assessment_receipt_sha256']==se.sha(receipt) and
             digest(surface)==meta['sha256'] and digest(lighting)==meta['lighting_sha256'],'Changed display provenance')
    records=np.frombuffer(surface,dtype=[('xyz','<f4',3),('class','<u4')]);counts=np.bincount(records['class'],minlength=3).tolist()
    se.check(len(records)==meta['sample_count']==1_000_000 and len(lighting)==3_000_000 and counts==meta['counts'] and
             [counts[0],sum(counts[:2])]==[assessment['merged']['coverage'][k]['hits'] for k in ('3mm','100mm')],'Changed display counts')
    base=ROOT/'analysis/coverage10';three=ROOT/'node_modules/three'
    page=(base/'index.html').read_text(encoding='utf8').replace('Release 10 &nbsp; / &nbsp; Adaptive fixed + wrist','Release 11 &nbsp; / &nbsp; Operator-interrupted run')
    page=page.replace('Saved evaluation · 1,000,000 area-weighted reference samples · all surfaces','Interrupted R11 · 288 detail windows + 45 accepted wrist views · 1M area samples')
    script=(base/'view.js').read_text(encoding='utf8').replace("meta.run_id!=='r10-augmented-rover-validation'",'meta.run_id!=='+json.dumps(meta['run_id'])).replace('965129,33750,1121',','.join(map(str,counts)))
    assets={'/':page.encode(),'/view.js':script.encode(),'/surface.json':json.dumps(meta).encode(),'/surface.bin':surface,'/lighting.bin':lighting,
            '/three.module.js':(three/'build/three.module.js').read_bytes(),'/three.core.js':(three/'build/three.core.js').read_bytes(),
            '/OrbitControls.js':(three/'examples/jsm/controls/OrbitControls.js').read_bytes()}
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args):pass
        def do_GET(self):
            path=self.path.partition('?')[0]
            if path not in assets or self.headers.get_all('Host')!=[f'127.0.0.1:{port}'] or self.headers.get('Sec-Fetch-Site')=='cross-site' and self.headers.get('Sec-Fetch-Mode')!='navigate':
                return self.send_error(404)
            data=assets[path];mime={'.bin':'application/octet-stream','.json':'application/json','.js':'text/javascript'}.get(Path(path).suffix,'text/html; charset=utf-8')
            self.send_response(200)
            for k,v in {'Content-Type':mime,'Content-Length':str(len(data)),'Cache-Control':'no-store','X-Content-Type-Options':'nosniff',
                        'Referrer-Policy':'no-referrer','Cross-Origin-Resource-Policy':'same-origin',
                        'Content-Security-Policy':"default-src 'self'; style-src 'unsafe-inline'; script-src 'self' 'unsafe-inline'; object-src 'none'; frame-ancestors 'none'; base-uri 'none'"}.items():self.send_header(k,v)
            self.end_headers();self.wfile.write(data)
    with ThreadingHTTPServer(('127.0.0.1',port),Handler) as server:
        print(f'Verified interrupted R11 coverage http://127.0.0.1:{port}/',flush=True);server.serve_forever()


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('job',type=Path);p.add_argument('dest',type=Path)
    p.add_argument('--reference',type=Path);p.add_argument('--port',type=int,default=5209);p.add_argument('--serve',action='store_true')
    a=p.parse_args()
    if a.reference:export(a.job,a.reference,a.dest)
    if a.serve:serve(a.job,a.dest,a.port)
