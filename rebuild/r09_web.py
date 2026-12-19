"""Read-only loopback viewer of recorded R09 strips and compressed native frames."""
import argparse
from http.server import ThreadingHTTPServer
from pathlib import Path
import re
import numpy as np
from urllib.parse import urlsplit
from .r08_web import packet,model,Local
from .web import STATIC
from .r08_nav import read
from . import display
from .r09_runner import FIXED,PREPARED
from .r09_store import measured,frame_bytes,Mobile
from .r09_export import Combined
from .r08_capture import digest

HERE=Path(__file__).parent


def scene(out):
    run=read(FIXED/'combined/run.json')
    motion=read(out/'motion.json')
    fusion=read(out/'fusion.json')
    trace=motion['trace']
    meta,model_bytes=model(trace)
    rays=display.guides()
    prepared=Path(read(out/'request.json').get('prepared',str(PREPARED)))
    with np.load(prepared/'mission.npz',allow_pickle=False) as f:
        fixed=f['display'].astype('<f4')
    skip=max(1,(fusion['mobile_points']+219999)//220000)
    mobile=[]
    exposures=[]
    for i,frame in enumerate(fusion['frames']):
        p=np.frombuffer(frame_bytes(out,i,frame),'<f4').reshape(-1,3)[::skip].copy()
        mobile.append(p.tobytes())
        exposures.append(dict(time=frame['t'],count=len(p),accepted=frame['accepted'],points=frame['points'],
            reason=frame['reason'],valid=frame['valid'],backend=frame['backend']))
    summary=out/'summary.json'
    size=(read(summary)['merged_bytes'] if summary.exists()
          else Mobile(out,fusion['frames'],fusion['mobile_points']).size)
    result=dict(product=meta,compact=True,backend='mujoco_warp CUDA',
        stations=[dict(id=v['id'],xyz=v['xyz'],rotation=v['rotation']) for v in run['stations']],
        p40=rays['p40'],navigation=rays['rover'][8:],acquisition=rays['acquisition'],inactive=rays['rover'][:8],
        duration=motion['duration_s'],status=motion['status'],fixed=len(fixed),
        events=motion['events'],seating=motion['stats']['wrist']['fixed_mesh_contacts'],
        track=[[v['time'],*v['xy'],v['mode']] for v in trace],
        routes=[e['plan']['path'] for e in motion['replans'] if e.get('plan')],
        exposures=exposures,total=fusion['merged_points'],size=size,fov=fusion['sensor']['fov_deg'],
        distance=fusion['sensor']['range_m'],fixed_s=run['duration_s'],wrist=fusion['mobile_points'])
    return packet(result,[fixed.tobytes(),*mobile,model_bytes])


class Replay(Local):
    def do_POST(self):
        self.reply(403,{})

    def do_GET(self):
        if not self.valid():
            return self.reply(403,{})
        url=urlsplit(self.path).path
        out=self.server.out
        if url=='/status':
            return self.reply(200,dict(ready=True,upload=False,working=False,pending=False,message='R09 measured strip replay'))
        if url in ('/three.module.js','/three.core.js','/OrbitControls.js'):
            return self.binary(STATIC[url].read_bytes(),'text/javascript')
        if url=='/':
            html=(HERE/'r08.html').read_text(encoding='utf8').replace('08 &nbsp; / &nbsp; ENGINEERING TRIAL',
                '09 &nbsp; / &nbsp; MEASURED STRIPS')
            if not (out/'summary.json').exists():
                html=html.replace('href="/merged.ply">Merged PLY','href="/mobile.ply">Wrist PLY')
            return self.binary(html.encode(),'text/html; charset=utf-8')
        if url=='/r08.js':
            return self.binary((HERE/'r08.js').read_bytes(),'text/javascript')
        if url=='/gst':
            return self.binary(display.product('p40-gst'))
        if url=='/model':
            if self.server.cache is None:
                self.server.cache=scene(out)
            return self.binary(self.server.cache)
        if match:=re.fullmatch(r'/depth/([0-9]{1,5})',url):
            i=int(match[1])
            f=read(out/'fusion.json')['frames']
            if i>=len(f): return self.reply(404,{})
            z,_=measured(out,i,f[i])
            return self.binary(z[::4,::4].tobytes())
        if url in ('/motion.json','/fusion.json','/mission-result.json','/summary.json'):
            path=out/url[1:]
            if not path.exists(): return self.reply(404,{})
            return self.binary(path.read_bytes(),'application/json')
        fusion=read(out/'fusion.json')
        if url=='/mobile.ply':
            return self.cloud(Mobile(out,fusion['frames'],fusion['mobile_points']),fusion['sha256']['mobile.ply'])
        if url=='/merged.ply' and (out/'summary.json').exists():
            s=read(out/'summary.json')
            if s['fusion_sha256']!=digest(out/'fusion.json') or s['motion_sha256']!=digest(out/'motion.json'):
                return self.reply(409,{})
            return self.cloud(Combined(FIXED,out),s['merged_sha256'])
        return self.reply(404,{})


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('out',type=Path)
    p.add_argument('--port',type=int,default=5200)
    a=p.parse_args()
    with ThreadingHTTPServer(('127.0.0.1',a.port),Replay) as server:
        server.out=a.out.resolve(strict=True)
        server.cache=None
        print(f'http://127.0.0.1:{a.port}/',flush=True)
        server.serve_forever()
