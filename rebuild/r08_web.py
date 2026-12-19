"""Local R08 repro viewer. No historical replay URLs or evaluator inputs."""
import argparse
import hashlib
import re
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import secrets
import struct
import threading
from urllib.parse import urlsplit

import numpy as np
import mujoco as mj

from . import merged_stream,display,r08_runner
from .web import Handler,STATIC
from .r08_nav import read
from .r08_pixels import mobile_path,ids_path
from .r08_robot import build
from .r08_mount import attach
from .r08_hardware import validate
from .mobile_rig import BASE

HERE=Path(__file__).parent


def depth_panel(out,i):
    frame=read(out/'mr130'/f'{i:05d}.json')
    path=out/'mr130'/f'{i:05d}.z.npy'
    if frame['depth']!=path.name or hashlib.sha256(path.read_bytes()).hexdigest()!=frame['depth_sha256']:
        raise ValueError('Depth record changed')
    depth=np.load(path,mmap_mode='r',allow_pickle=False)
    if depth.shape!=(2048,2448) or depth.dtype!='<f4':
        raise ValueError('Invalid native depth dimensions')
    return depth[::4,::4].tobytes()


def model(trace):
    """Display FK only. Cache world transforms from recorded joint states."""
    m,d=build(tool=attach,driven=True)
    ids=np.flatnonzero(m.geom_group==3)
    meta=[]
    parts=[]
    for k in ids:
        mid=m.geom_dataid[k]
        a=m.mesh_vertadr[mid]
        b=m.mesh_faceadr[mid]
        xyz=m.mesh_vert[a:a+m.mesh_vertnum[mid]][m.mesh_face[b:b+m.mesh_facenum[mid]]].reshape(-1,3)
        meta.append([m.geom(int(k)).name,np.rint(m.geom_rgba[k,:3]*255).astype(int).tolist(),len(xyz)])
        parts.append(xyz.astype('<f4').tobytes())
    base=m.body(BASE).id
    sensor=m.site('mr130_optical').id
    matrices=np.empty((len(trace),len(ids)+2,3,4),'<f4')
    for frame,step in zip(matrices,trace):
        d.qpos[:]=[*step['xy'],step['yaw'],*step['wheels'],*step['q']]
        mj.mj_forward(m,d)
        frame[:-2,:,:3]=d.geom_xmat[ids].reshape(-1,3,3)
        frame[:-2,:,3]=d.geom_xpos[ids]
        frame[-2,:,:3]=d.xmat[base].reshape(3,3)
        frame[-2,:,3]=[*step['xy'],0]
        frame[-1,:,:3]=d.site_xmat[sensor].reshape(3,3)
        frame[-1,:,3]=d.site_xpos[sensor]
        if not np.allclose(d.xpos[base,:2],step['xy'],atol=1e-6):
            raise ValueError('Base frame mismatch')
    return meta,b''.join(parts+[matrices.tobytes()])


def packet(meta,blobs):
    data=json.dumps(meta,separators=(',',':'),allow_nan=False).encode()
    data+=b' '*(-len(data)%4)
    return b''.join([struct.pack('<I',len(data)),data,*blobs])


def pending(job,run):
    """Only closed frame files. Never open a live PLY or pass off a proposal as executed."""
    from .r08_sensor import recover
    from .r08_capture import digest
    with np.load(job/'mission.npz') as npz:
        fixed=npz['display'].astype('<f4')
    records=job/'combined/mr130'
    frames=[read(p) for p in sorted(records.glob('?????.json'))]
    count=sum(x['points'] for x in frames)
    skip=max(1,(count+219999)//220000)
    data=[fixed.tobytes()]
    shots=[]
    for i,x in enumerate(frames):
        depth=records/f'{i:05d}.z.npy'
        pixels=ids_path(job/'combined',i,x)
        if digest(depth)!=x['depth_sha256'] or digest(pixels)!=x['pixels_sha256']:
            raise ValueError('Saved observation changed')
        ids=np.load(pixels,mmap_mode='r',allow_pickle=False)
        if len(ids)!=x['points']:
            raise ValueError('Changed observation length')
        sample=recover(ids[::skip],np.load(depth,mmap_mode='r',allow_pickle=False),np.array(x['estimated_world_T_camera']))
        data.append(sample.tobytes())
        shots.append(dict(time=x['t'],count=len(sample),accepted=x['accepted'],points=x['points'],
                          valid=x['valid'],backend=x['backend']))
    return packet(dict(live=True,compact=bool(run.get('compact')),fixed=len(fixed),total=run['points']+count,
                    wrist=count,exposures=shots,events=[],seating=[],size=0,backend=frames[-1]['backend'] if frames else 'pending'),data)


def scene(job):
    out=job/'combined'
    run=read(out/'run.json')
    validate(run['installed_ids'])
    if not (job/'mission-result.json').is_file():
        return pending(job,run)
    motion=read(out/'motion.json')
    fusion=read(out/'fusion.json')
    summary=read(out/'summary.json')
    trace=motion['trace']
    meta,model_bytes=model(trace)
    rays=display.guides()
    with np.load(job/'mission.npz') as npz:
        fixed=npz['display'].astype('<f4')
    mobile=[]
    exposures=[]
    skip=max(1,(fusion['mobile_points']+219999)//220000)
    with mobile_path(out,fusion).open('rb') as f:
        from .r08_fixed import header
        f.seek(len(header(fusion['mobile_points'])))
        for fr in fusion['frames']:
            n=fr['points']
            points=np.frombuffer(f.read(12*n),dtype='<f4').reshape(n,3)[::skip].copy()
            mobile.append(points.tobytes())
            exposures.append(dict(time=fr['t'],count=len(points),accepted=fr['accepted'],points=n,
                reason=fr['reason'],valid=fr['valid'],backend=fr['backend']))
    meta=dict(product=meta,compact=bool(run.get('compact')),backend=motion.get('backend','mujoco'),
               stations=[dict(id=v['id'],xyz=v['xyz'],rotation=v['rotation'])
               for v in run['stations']],p40=rays['p40'],navigation=rays['rover'][8:],
               acquisition=rays['acquisition'],inactive=rays['rover'][:8],
               duration=motion['duration_s'],status=motion['status'],fixed=len(fixed),
               events=motion['events'],seating=motion['stats']['wrist']['fixed_mesh_contacts'],
               track=[[v['time'],*v['xy'],v['mode']] for v in trace],
               routes=[e['plan']['path'] for e in motion['replans'] if e.get('plan')],
               exposures=exposures,total=summary['points'],size=summary['merged_bytes'],
               fov=fusion['sensor']['fov_deg'],distance=fusion['sensor']['range_m'],
               fixed_s=run['duration_s'],wrist=fusion['mobile_points'])
    return packet(meta,[fixed.tobytes(),*mobile,model_bytes])


class Local(Handler):
    def log_message(self,*args):
        pass

    def valid(self):
        return self.headers.get('Host')==f'127.0.0.1:{self.server.server_port}' and self.headers.get(
            'Sec-Fetch-Site','none') in ('none','same-origin')

    def binary(self,data,mime='application/octet-stream'):
        self.headers_for(200,mime,len(data))
        self.wfile.write(data)

    def do_GET(self):
        if not self.valid():
            return self.reply(403,{})
        url=urlsplit(self.path).path
        s=self.server
        live=s.job is not None and not (s.job/'mission-result.json').is_file()
        count=len(list((s.job/'combined/mr130').glob('?????.json'))) if live else None
        if url=='/status':
            return self.reply(200,dict(ready=s.job is not None,upload=s.root is not None,working=s.gate.locked(),
                                        message=s.note,pending=live,closed=count))
        if url in ('/three.module.js','/three.core.js','/OrbitControls.js'):
            return self.binary(STATIC[url].read_bytes(),'text/javascript')
        if url in ('/','/r08.js'):
            return self.binary((HERE/('r08.html' if url=='/' else 'r08.js')).read_bytes(),
                               'text/html; charset=utf-8' if url=='/' else 'text/javascript')
        job=s.job
        if not job:
            return self.reply(404,{})
        if url=='/model':
            with s.guard:
                if s.cache is None or (live,count)!=s.version:
                    s.cache=scene(job)
                    s.version=(live,count)
                data=s.cache
            return self.binary(data)
        if url=='/gst':
            return self.binary(display.product('p40-gst'))
        out=job/'combined'
        if match:=re.fullmatch(r'/depth/([0-9]{1,5})',url):
            try:
                return self.binary(depth_panel(out,int(match[1])))
            except (ValueError,IndexError,OSError):
                return self.reply(404,{})
        if live:
            return self.reply(409,dict(message='Full export available after completion'))
        if url in ('/motion.json','/fusion.json','/summary.json','/run.json'):
            return self.binary((out/url[1:]).read_bytes(),'application/json')
        if url=='/mission-result.json':
            return self.binary((job/'mission-result.json').read_bytes(),'application/json')
        if url in ('/merged.ply','/mobile.ply','/scan.ply'):
            info=read(out/'summary.json')
            if info.get('compact') and url!='/mobile.ply':
                from .r08_compact_bridge import Cloud
                cloud=Cloud(out,mobile=url=='/merged.ply')
                return self.cloud(cloud,cloud.digest)
            if url=='/merged.ply':
                cloud=merged_stream.load(out,out/merged_stream.INDEX)
                return self.cloud(cloud,cloud.digest)
            path=mobile_path(out) if url=='/mobile.ply' else out/url[1:]
            return self.cloud(path,info['files'][url[1:]])
        return self.reply(404,{})

    def do_POST(self):
        s=self.server
        if not s.root or not self.valid() or self.headers.get('Origin')!=f'http://127.0.0.1:{s.server_port}' or self.path!='/new':
            return self.reply(403,{})
        size=self.headers.get('Content-Length','')
        if not size.isdecimal() or len(size)>10 or not 84<=int(size)<=128*1024**2 or self.headers.get('Transfer-Encoding'):
            return self.reply(413,{})
        if not s.gate.acquire(False):
            return self.reply(409,{})
        try:
            from .r08_strict_mission import admission
            admission(s.root)
            self.connection.settimeout(30)
            src=s.root/(secrets.token_hex(12)+'.stl')
            with src.open('xb') as f:
                left=int(size)
                while left:
                    buf=self.rfile.read(min(1048576,left))
                    if not buf:
                        raise ValueError('Short upload')
                    f.write(buf)
                    left-=len(buf)
            s.note='Starting both native passes'
            def acquire():
                try:
                    job=src.with_suffix('')
                    r08_runner.run(src,job,lambda msg:setattr(s,'note',msg))
                    with s.guard:
                        s.cache=None
                        s.job=job
                except Exception as error:
                    s.note='Acquisition stopped. Check local worker log.'
                    import traceback
                    traceback.print_exception(error)
                finally:
                    s.gate.release()
            threading.Thread(target=acquire).start()
        except Exception:
            s.gate.release()
            return self.reply(409,dict(message='Check free storage and native acquisition settings'))
        self.reply(202,{})


def serve(job,root,port,follow=False):
    if job is not None and follow:
        if not (job/'mission.npz').is_file():
            raise ValueError('Need measured map')
    elif job is not None:
        if read(job/'combined/summary.json').get('compact'):
            from .r08_compact_bridge import Cloud
            Cloud(job/'combined')
        else:
            merged_stream.load(job/'combined',job/'combined'/merged_stream.INDEX)
    server=ThreadingHTTPServer(('127.0.0.1',port),Local)
    server.job,server.root,server.cache=job,root,None
    server.version=None
    server.gate,server.guard=threading.Lock(),threading.Lock()
    server.note='Saved local replay' if job else 'Select STL'
    print(f'http://127.0.0.1:{server.server_port}/',flush=True)
    server.serve_forever()


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('job',nargs='?',type=Path)
    parser.add_argument('--jobs',type=Path,help='Explicitly enable new acquisitions below this existing directory')
    parser.add_argument('--port',type=int,default=5198)
    parser.add_argument('--follow',action='store_true',help='Allow closed observations to be viewed during this drive')
    args=parser.parse_args()
    if not args.jobs and not args.job:
        parser.error('Provide a recorded job or --jobs folder')
    serve(args.job,args.jobs,args.port,args.follow)
