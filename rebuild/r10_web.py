"""Loopback upload/replay for the manually started R10 engineering service."""
import argparse
from http.server import ThreadingHTTPServer
from pathlib import Path
import re
import secrets
import shutil
import threading
import subprocess
from urllib.parse import urlsplit
import numpy as np
from .r08_web import packet,model,Local
from .web import STATIC
from .r08_nav import read
from .r08_capture import digest
from . import display
from .r09_store import measured,frame_bytes,Mobile
from .r10_export import Cloud
from .r10_runner import PRIMARY,SECONDARY,FLOOR,fresh_admission

HERE=Path(__file__).parent


def powered_rig(run):
    if run.get('hardware_profile')!='r11-geb271-v1':return None
    if digest(HERE/'r11_powered_scene.py')!=run['build_hashes']['rebuild/r11_powered_scene.py']:
        raise ValueError('Changed powered fixture visualization geometry')
    stage=Path(run['stages'][0]['root'])
    seal=read(stage/'fixed-stage.json')
    if digest(stage/'fixed-stage.json')!=run['stages'][0]['seal'] or digest(stage/'physics-seating.json')!=seal['sha256']['physics-seating.json']:
        raise ValueError('Changed powered physics display witness')
    return read(stage/'physics-seating.json')['render_rig']


def pack_powered_rig(rig):
    from .r11_powered_scene import station_power_meshes
    metadata=[];payload=[]
    for station,origin,rotation in rig:
        _,parts=station_power_meshes((station,np.asarray(origin),np.asarray(rotation)))
        for name,color,mesh,_ in parts:
            vertices=np.asarray(mesh.triangles,dtype='<f4').reshape(-1,3)
            metadata.append([f'S{station:02}-{name}',list(color),len(vertices)])
            payload.append(vertices.tobytes())
    return packet(metadata,payload)


def powered_parts(run):
    return pack_powered_rig(powered_rig(run))


def scene(out):
    run=read(out/'fixed/run.json')
    motion=read(out/'motion/motion.json')
    fusion=read(out/'motion/fusion.json')
    summary=(read(out/'summary.json') if (out/'summary.json').is_file()
             else dict(points=fusion['merged_points'],
                       merged_bytes=Mobile(out/'motion',fusion['frames'],fusion['mobile_points']).size))
    trace=motion['trace']
    product,model_bytes=model(trace)
    rays=display.guides()
    with np.load(out/'fixed/mission.npz',allow_pickle=False) as f:
        fixed=f['display'].astype('<f4')
    skip=max(1,(fusion['mobile_points']+219999)//220000)
    mobile=[]
    exposures=[]
    for i,frame in enumerate(fusion['frames']):
        p=np.frombuffer(frame_bytes(out/'motion',i,frame),'<f4').reshape(-1,3)[::skip].copy()
        mobile.append(p.tobytes())
        exposures.append(dict(time=frame['t'],count=len(p),accepted=frame['accepted'],points=frame['points'],
                              reason=frame['reason'],valid=frame['valid'],backend=frame['backend']))
    rig=powered_rig(run)
    stations=([dict(id=s,xyz=x,rotation=R) for s,x,R in rig] if rig else
              [dict(id=s['id'],xyz=s['xyz'],rotation=s['rotation']) for s in run['stations']])
    info=dict(product=product,compact=True,backend='mujoco_warp CUDA',powered=bool(rig),stations=stations,
              p40=rays['p40'],navigation=rays['rover'][8:],acquisition=rays['acquisition'],inactive=rays['rover'][:8],
              duration=motion['duration_s'],status=motion['status'],fixed=len(fixed),events=motion['events'],
              seating=motion['stats']['wrist']['fixed_mesh_contacts'],
              track=[[v['time'],*v['xy'],v['mode']] for v in trace],
              routes=[e['plan']['path'] for e in motion['replans'] if e.get('plan')],
              exposures=exposures,total=summary['points'],size=summary['merged_bytes'],
              fov=fusion['sensor']['fov_deg'],distance=fusion['sensor']['range_m'],
              fixed_s=run['duration_s'],wrist=fusion['mobile_points'])
    if rig:
        ledger=run['power_ledger'];info['energy']=dict(scenario=ledger['profile']['scenario'],
            operating_w=ledger['profile']['operating_w'],elapsed_s=ledger['elapsed_s'],
            max_stress_pass=ledger['energy_scenarios']['maximum']['within_model_budget'],layout=run['layout_variant'])
        assessment=out/'assessment.json'
        if assessment.is_file():
            metrics=read(assessment)
            if metrics['merged_sha256']!=summary['merged_sha256']:
                raise ValueError('Offline assessment belongs to a different sealed cloud')
            info['assessment']={k:metrics['merged']['coverage'][k]['percent'] for k in ('3mm','100mm')}
    return packet(info,[fixed.tobytes(),*mobile,model_bytes])


class Service(Local):
    def worker_command(self,source,job):
        s=self.server
        from .r10_manual import GPU,environment
        powered=getattr(s,'powered_config',None)
        if powered is not None:
            from .r11_storage import runtime_environment
            env=runtime_environment(job.parent,True)
            command=[str(GPU),'-B','-u','-m','rebuild.r11_runner','--source',str(source),'--job',str(job),
                     '--surveys',str(s.surveys),'--windows',str(s.windows)]
            for key,value in powered.items():command.extend(['--'+key.replace('_','-'),str(value)])
            for root in getattr(s,'storage_roots',[]):command.extend(['--storage-root',str(root)])
            if getattr(s,'external_only',False):command.append('--external-only')
            env['GRAYMATTER_R11_MANUAL']='1';env['GRAYMATTER_R11_UPLOAD']='1'
        else:
            env=environment(True)
            command=[str(GPU),'-B','-u','-m','rebuild.r10_runner',str(source),str(job),
                     '--surveys',str(s.surveys),'--detail-windows',str(s.windows)]
            if s.power_profile:command.extend(['--power-profile',str(s.power_profile)])
        return command,env

    def start_worker(self,source,job):
        s=self.server
        def acquire():
            try:
                command,env=self.worker_command(source,job)
                with subprocess.Popen(command,cwd=HERE.parent,env=env,
                                      stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,
                                      encoding='utf8',errors='replace') as worker:
                    for line in worker.stdout:
                        s.note=line.rstrip()
                    if worker.wait()!=0:
                        raise RuntimeError('Worker failed; inspect saved progress logs')
                if not (job/'summary.json').is_file():
                    raise RuntimeError('Worker exited without a sealed result')
                s.cache=None
                s.out=job
                s.note='Completed measured R11 result' if getattr(s,'powered_config',None) is not None else 'Completed measured R10 result'
                if getattr(s,'evaluate',False):
                    from .r10_manual import DESKTOP,environment
                    s.note='Sealed R11 cloud; independent offline assessment in progress'
                    if getattr(s,'powered_config',None) is not None:
                        from .r11_storage import runtime_environment
                        audit_env=runtime_environment(job.parent,False)
                    else:
                        audit_env=environment(False)
                    with subprocess.Popen([str(DESKTOP),'-B','-u','-m','analysis.r10_audit',str(job),str(source)],
                        cwd=HERE.parent,env=audit_env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,
                        encoding='utf8',errors='replace') as audit:
                        for line in audit.stdout:s.note=line.rstrip()
                        if audit.wait()!=0:
                            raise RuntimeError('Cloud sealed; offline assessment failed. Review saved evidence and run the offline audit separately.')
                    s.cache=None
                    s.note='R11 cloud and independent offline assessment sealed'
            except Exception as exc:
                s.note=str(exc)
            finally:
                s.gate.release()
        s.note='Starting native fixed surveys'
        threading.Thread(target=acquire).start()

    def do_POST(self):
        s=self.server
        if (not s.allow_upload or not self.valid() or self.path!='/new' or
                self.headers.get('Origin')!=f'http://127.0.0.1:{s.server_port}'):
            return self.reply(403,{})
        size=self.headers.get('Content-Length','')
        if not size.isdecimal() or len(size)>10 or not 84<=int(size)<=128*1024**2 or self.headers.get('Transfer-Encoding'):
            return self.reply(413,{})
        if not s.gate.acquire(False):
            return self.reply(409,dict(message='A job is already running'))
        try:
            from .r10_power import profile,begin,window_allowance
            from .r10_detail import COARSE_SECONDS,DETAIL_SECONDS
            powered=getattr(s,'powered_config',None)
            stem=('r11-' if powered is not None else 'r10-')+secrets.token_hex(10)
            primary=getattr(s,'primary_root',PRIMARY)
            job=primary/stem
            if powered is not None:
                from .r11_power import engineering
                from .r11_runner import PoweredScene
                PoweredScene.load(powered['layout'])
                power=engineering(**{k:v for k,v in powered.items() if k not in
                    ('layout','logical_windows','anchors','budget_windows','budget_rover_views')})
            else:
                power=profile(s.power_profile)
                if power['configured']:
                    raise ValueError('External pack scene integration is pending')
            if window_allowance(begin(s.surveys,power),1,COARSE_SECONDS,DETAIL_SECONDS)<1:
                raise ValueError('Two surveys exhaust the modeled detail allowance; start the one-survey engineering mode')
            if powered is not None:
                from .r11_storage import profile as storage_profile
                fresh_admission(job,s.windows,s.surveys,power,storage_profile(getattr(s,'storage_roots',[]),getattr(s,'external_only',False)))
            else:fresh_admission(job,s.windows,s.surveys,power)
            source=primary/(stem+'.stl')
            self.connection.settimeout(30)
            remaining=int(size)
            if shutil.disk_usage(primary).free<FLOOR+500_000_000+remaining:
                raise ValueError('Upload would breach the primary storage reserve')
            with source.open('xb') as f:
                while remaining:
                    amount=min(remaining,1<<20)
                    if shutil.disk_usage(primary).free<FLOOR+500_000_000+amount:
                        raise ValueError('Upload would breach the primary storage reserve')
                    b=self.rfile.read(amount)
                    if not b:
                        raise ValueError('Incomplete upload')
                    f.write(b)
                    remaining-=len(b)
            self.start_worker(source,job)
        except Exception as exc:
            s.gate.release()
            return self.reply(409,dict(message=str(exc)))
        return self.reply(202,{})

    def do_GET(self):
        if not self.valid():
            return self.reply(403,{})
        url=urlsplit(self.path).path
        s=self.server
        out=s.out
        if url=='/status':
            return self.reply(200,dict(ready=out is not None,upload=s.allow_upload,
                   working=s.gate.locked(),pending=False,message=s.note))
        if url in ('/three.module.js','/three.core.js','/OrbitControls.js'):
            return self.binary(STATIC[url].read_bytes(),'text/javascript')
        if url=='/':
            html=(HERE/'r08.html').read_text(encoding='utf8').replace(
                '08 &nbsp; / &nbsp; ENGINEERING TRIAL','10 &nbsp; / &nbsp; ADAPTIVE FIXED + STRIPS')
            if (getattr(s,'powered_config',None) is not None or out is not None and
                    read(out/'fixed/run.json').get('hardware_profile')=='r11-geb271-v1'):
                html=html.replace('10 &nbsp; / &nbsp; ADAPTIVE FIXED + STRIPS','11 &nbsp; / &nbsp; GEB271 POWERED ENGINEERING')
            if out is not None and not (out/'summary.json').is_file():
                html=html.replace('href="/merged.ply">Merged PLY','href="/mobile.ply">Wrist PLY')
            return self.binary(html.encode(),'text/html; charset=utf-8')
        if url=='/r08.js':
            script=(HERE/'r08.js').read_text(encoding='utf8')
            script=script.replace("if(!r.ok)throw Error('Local request failed ('+r.status+') '+path)",
                "if(!r.ok){const detail=await r.json().catch(()=>({}));throw Error(detail.message||'Local request failed ('+r.status+') '+path)}")
            script=script.replace("}catch{put('status','Upload held. Check capacity and local worker settings.')}",
                "}catch(error){put('status',error.message)}")
            script=script.replace('for(const s of m.stations){',"if(m.powered){const [parts,power]=packet(await (await fetchOK('/power')).arrayBuffer());for(const [name,rgb,n] of parts){const part=mesh(power(n*3),rgb);part.name=name;scene.add(part)}}\n  for(const s of m.stations){")
            script=script.replace("if(m.compact)$('facts')", "if(m.powered)$('facts').querySelector('small').textContent=`GEB271 ${m.energy.layout} · ${m.energy.operating_w} W ${m.energy.scenario} · 95 W stress ${m.energy.max_stress_pass?'within budget':'exceeded'} · engineering only`; else if(m.compact)$('facts')")
            script=script.replace("put('numbers',m.total.toLocaleString()+' measured rows · display subset')",
                "put('numbers',m.total.toLocaleString()+' measured rows · display subset'+(m.assessment?` · offline ${m.assessment['3mm'].toFixed(4)}% / 3 mm · ${m.assessment['100mm'].toFixed(4)}% / 100 mm`:''))")
            return self.binary(script.encode(),'text/javascript')
        if out is None:
            return self.reply(404,{})
        if url=='/gst':
            return self.binary(display.product('p40-gst'))
        if url=='/power':
            run=read(out/'fixed/run.json')
            return self.binary(powered_parts(run)) if powered_rig(run) else self.reply(404,{})
        if url=='/model':
            if s.cache is None:
                s.cache=scene(out)
            return self.binary(s.cache)
        if match:=re.fullmatch(r'/depth/([0-9]{1,5})',url):
            i=int(match[1])
            frames=read(out/'motion/fusion.json')['frames']
            if i>=len(frames):
                return self.reply(404,{})
            z,_=measured(out/'motion',i,frames[i])
            return self.binary(z[::4,::4].tobytes())
        if url in ('/motion.json','/fusion.json','/mission-result.json','/mobile-energy.json'):
            file=out/'motion'/url[1:]
            return self.binary(file.read_bytes(),'application/json') if file.is_file() else self.reply(404,{})
        if url=='/summary.json':
            if not (out/'summary.json').is_file():
                return self.reply(404,{})
            return self.binary((out/'summary.json').read_bytes(),'application/json')
        if url=='/assessment.json':
            file=out/'assessment.json'
            return self.binary(file.read_bytes(),'application/json') if file.is_file() else self.reply(404,{})
        if url=='/merged.ply':
            if not (out/'summary.json').is_file():
                return self.reply(409,dict(message='Short validation has no full merged-stream digest'))
            return self.cloud(Cloud(out),read(out/'summary.json')['merged_sha256'])
        if url=='/mobile.ply':
            f=read(out/'motion/fusion.json')
            return self.cloud(Mobile(out/'motion',f['frames'],f['mobile_points']),f['sha256']['mobile.ply'])
        if url=='/scan.ply':
            if not (out/'fixed/fixed-index.json').is_file():
                return self.reply(409,dict(message='Short validation uses an immutable fixed manifest'))
            return self.cloud(Cloud(out,mobile=False),read(out/'fixed/fixed-index.json')['sha256'])
        return self.reply(404,{})


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('out',type=Path,nargs='?')
    p.add_argument('--port',type=int,default=5202)
    p.add_argument('--allow-upload',action='store_true')
    p.add_argument('--surveys',type=int,choices=(1,2),default=2)
    p.add_argument('--windows',type=int,default=32)
    p.add_argument('--power-profile',type=Path)
    p.add_argument('--r11',action='store_true',help='Opt-in powered engineering upload profile')
    p.add_argument('--evaluate',action='store_true',help='Independent offline assessment after R11 upload closes')
    p.add_argument('--scenario',choices=('nominal','max'),default='nominal')
    p.add_argument('--layout',choices=('original','s04'),default='original')
    p.add_argument('--logical-windows',type=int,default=96)
    p.add_argument('--anchors',type=int,default=4096)
    p.add_argument('--storage-root',type=Path,action='append',default=[])
    p.add_argument('--primary-root',type=Path)
    p.add_argument('--output-volume',type=Path)
    p.add_argument('--external-only',action='store_true')
    p.add_argument('--budget-windows',type=int,default=369)
    p.add_argument('--budget-rover-views',type=int,default=100)
    p.add_argument('--usable-fraction',type=float,default=.8)
    p.add_argument('--reserve-fraction',type=float,default=.05)
    p.add_argument('--startup-s',type=float,default=60.)
    p.add_argument('--stage-overhead-s',type=float,default=20.)
    p.add_argument('--timing-factor',type=float,default=2.)
    a=p.parse_args()
    if not a.out and not a.allow_upload:
        p.error('Choose a recorded run or explicit upload mode')
    if a.r11 and (not a.allow_upload or a.power_profile or a.out):
        p.error('R11 is an explicit fresh powered upload profile')
    if a.evaluate and not a.r11:p.error('Post-close assessment applies to explicit R11 upload mode')
    if a.r11:
        from .r11_storage import configuration
        primary,storage_roots,storage=configuration(a.storage_root,a.primary_root,a.output_volume,a.external_only)
    elif a.storage_root or a.primary_root is not None or a.output_volume is not None or a.external_only:
        p.error('Additional storage configuration applies to R11 only')
    else:primary=PRIMARY;storage_roots=[]
    with ThreadingHTTPServer(('127.0.0.1',a.port),Service) as server:
        server.out=a.out.resolve(strict=True) if a.out else None
        server.cache=None;server.allow_upload=a.allow_upload
        server.surveys=a.surveys;server.windows=a.windows;server.power_profile=a.power_profile
        server.powered_config=({k:getattr(a,k) for k in ('scenario','layout','logical_windows','anchors','usable_fraction','reserve_fraction',
                              'startup_s','stage_overhead_s','timing_factor','budget_windows','budget_rover_views')} if a.r11 else None)
        server.primary_root=primary;server.storage_roots=storage_roots;server.external_only=a.external_only
        server.evaluate=a.evaluate
        server.gate=threading.Lock()
        server.note='Select STL for a fresh acquisition' if not a.out else 'R10 measured replay'
        print(f'http://127.0.0.1:{a.port}/',flush=True)
        server.serve_forever()
