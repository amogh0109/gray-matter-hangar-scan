"""Read-only R11 interrupted replay with bounded display-only trace sampling."""
import argparse
import json
from http.server import ThreadingHTTPServer
from pathlib import Path
import threading
from urllib.parse import urlsplit

import numpy as np

from .r10_web import Service,powered_rig,pack_powered_rig,HERE
from .r08_web import model,packet
from .r09_store import measured
from .r08_sensor import recover
from .r08_capture import digest,require
from . import display


def read(path):return json.loads(path.read_bytes())


def trace_and_routes(path,exposure_times):
    """Stream the large saved motion log; retain real records, never invent poses."""
    trace=[];routes=[];small={};active=None;buf=[];raw_count=0;last=None
    mode=None;times=set(round(x,5) for x in exposure_times)
    with path.open(encoding='utf8') as src:
        for line in src:
            if line.startswith('  "'):
                key=line.split('"',2)[1]
                if active in ('events','stats') and buf:
                    small[active]=json.loads(''.join(buf).rstrip().rstrip(','))
                active=key if key in ('trace','replans','events','stats') else None
                buf=[]
                if active in ('events','stats'):buf=[line.split(':',1)[1]]
                if key=='duration_s':small['duration_s']=float(line.split(':',1)[1].strip().rstrip(','))
                continue
            if active in ('events','stats'):
                buf.append(line);continue
            if active not in ('trace','replans'):continue
            if line.startswith('    {') and not line.startswith('     '):buf=[line]
            elif buf:
                buf.append(line)
                if line.startswith('    }') and not line.startswith('     '):
                    item=json.loads(''.join(buf).rstrip().rstrip(','));buf=[]
                    if active=='trace':
                        if raw_count%10==0 or item['mode']!=mode or round(item['time'],5) in times:
                            trace.append(item)
                        mode=item['mode'];last=item;raw_count+=1
                    elif item.get('plan'):routes.append(item['plan']['path'])
    require(last is not None and raw_count>0 and 'duration_s' in small and 'events' in small and 'stats' in small,
            'Incomplete stopped motion trace')
    if trace[-1]['time']!=last['time']:trace.append(last)
    return trace,routes,small,raw_count


def scene(job):
    run=read(job/'fixed/run.json');fusion=read(job/'motion/fusion.json');summary=read(job/'summary.json')
    stop=read(job/'operator-stop.json');assessment=read(job/'assessment.json')
    require(digest(job/'motion/motion.json')==stop['motion_sha256']==summary['motion_sha256'] and
            digest(job/'motion/fusion.json')==stop['fusion_sha256']==summary['fusion_sha256'] and
            assessment['merged_sha256']==summary['merged_sha256'] and stop['worker_stopped'],'Changed interrupted replay evidence')
    trace,routes,motion,raw_count=trace_and_routes(job/'motion/motion.json',[f['t'] for f in fusion['frames']])
    print(f'Replay retains {len(trace):,}/{raw_count:,} real recorded transforms (display sampling)',flush=True)
    product,model_bytes=model(trace);rays=display.guides()
    with np.load(job/'fixed/mission.npz',allow_pickle=False) as f:fixed=f['display'].astype('<f4')
    skip=max(1,(fusion['mobile_points']+219999)//220000)
    mobile=[];exposures=[]
    for i,frame in enumerate(fusion['frames']):
        if frame['points']:
            z,ids=measured(job/'motion',i,frame)
            p=recover(ids[::skip],z,np.asarray(frame['estimated_world_T_camera']))
        else:p=np.empty((0,3),'<f4')
        mobile.append(p.tobytes())
        exposures.append(dict(time=frame['t'],count=len(p),accepted=frame['accepted'],points=frame['points'],
                              reason=frame['reason'],valid=frame['valid'],backend=frame['backend']))
    rig=powered_rig(run);ledger=run['power_ledger']
    require(rig is not None,'Expected recorded powered physical fixtures')
    info=dict(product=product,compact=True,backend='mujoco_warp CUDA',powered=True,
              stations=[dict(id=s,xyz=x,rotation=R) for s,x,R in rig],p40=rays['p40'],
              navigation=rays['rover'][8:],acquisition=rays['acquisition'],inactive=rays['rover'][:8],
              duration=motion['duration_s'],status='Operator interrupted; arm stowed, braking unverified',fixed=len(fixed),
              events=motion['events'],seating=motion['stats']['wrist']['fixed_mesh_contacts'],
              track=[[v['time'],*v['xy'],v['mode']] for v in trace],routes=routes,exposures=exposures,
              total=summary['points'],size=summary['merged_bytes'],fov=fusion['sensor']['fov_deg'],
              distance=fusion['sensor']['range_m'],fixed_s=run['duration_s'],wrist=fusion['mobile_points'],
              energy=dict(scenario=ledger['profile']['scenario'],operating_w=ledger['profile']['operating_w'],
                          elapsed_s=ledger['elapsed_s'],max_stress_pass=ledger['energy_scenarios']['maximum']['within_model_budget'],layout=run['layout_variant']),
              assessment={k:assessment['merged']['coverage'][k]['percent'] for k in ('3mm','100mm')},
              interrupted=True,recorded_trace_count=raw_count,display_trace_count=len(trace))
    return packet(info,[fixed.tobytes(),*mobile,model_bytes])


class StoppedService(Service):
    def do_GET(self):
        if not self.valid():return self.reply(403,{})
        url=urlsplit(self.path).path
        if url=='/':
            html=(HERE/'r08.html').read_text(encoding='utf8').replace('08 &nbsp; / &nbsp; ENGINEERING TRIAL',
                '11 &nbsp; / &nbsp; OPERATOR-INTERRUPTED REPLAY')
            return self.binary(html.encode(),'text/html; charset=utf-8')
        if url=='/model':
            if self.server.cache is None:
                with self.server.model_lock:
                    if self.server.cache is None:self.server.cache=scene(self.server.out)
            return self.binary(self.server.cache)
        return super().do_GET()


def serve(job,port):
    require((job/'assessment.json').is_file() and read(job/'operator-stop.json')['worker_stopped'],'Stopped assessed run required')
    with ThreadingHTTPServer(('127.0.0.1',port),StoppedService) as server:
        server.out=job.resolve();server.allow_upload=False;server.cache=None;server.gate=threading.Lock()
        server.model_lock=threading.Lock();server.note='R11 interrupted measured replay; no acquisition'
        server.powered_config=None
        print(f'Interrupted R11 replay http://127.0.0.1:{port}/',flush=True);server.serve_forever()


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('job',type=Path);p.add_argument('--port',type=int,default=5207)
    a=p.parse_args();serve(a.job,a.port)
