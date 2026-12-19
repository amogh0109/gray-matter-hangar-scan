"""Read-only Release 08 trace player. PNG output never opens a display.
No simulator step, scan, STL of the upload, evaluation or planning.
"""
import argparse
import hashlib
import json
import math
import os
from functools import lru_cache
from pathlib import Path
import xml.etree.ElementTree as ET

os.environ.setdefault('PYGAME_HIDE_SUPPORT_PROMPT','1')
import pygame as pg
import mujoco as mj
import numpy as np
from scipy.spatial import cKDTree

from .mobile_rig import add_robot
from .mobile_profiles import SAFETY
from .r08_robot import JOINTS, OPTICAL, add_arm, STOW
from .r08_mount import attach
from .r08_optical import CAL, W, H, NEAR, FAR
from .r08_pixels import measured

SIZE=(1680,980)
PANEL=(1140,738)
INK=(11,18,28)
SLATE=(20,31,45)
WHITE=(237,244,250)
MUTED=(159,180,201)
LINE=(52,72,91)
MINT=(87,226,192)
GOLD=(255,191,106)
RED=(255,105,95)
ICE=(137,202,255)

@lru_cache(None)
def font(size,style):
    root=Path(os.environ.get('WINDIR','C:/Windows'))/'Fonts'
    name={'bold':'segoeuib','reg':'segoeui','mono':'consola'}[style]
    if (root/(name+'.ttf')).exists():
        return pg.font.Font(str(root/(name+'.ttf')),size)
    return pg.font.SysFont('monospace' if style=='mono' else 'sans',size,bold=style=='bold')

def label(canvas,xy,txt,size=19,color=WHITE,style='reg',right=False):
    glyph=font(size,style).render(str(txt),True,color)
    dest=glyph.get_rect(topright=xy) if right else glyph.get_rect(topleft=xy)
    canvas.blit(glyph,dest)

def line(s,color,points,width=1):
    points=np.asarray(points)
    if len(points)<2: return
    if width>1: pg.draw.lines(s,color,False,points.tolist(),width)
    pg.draw.aalines(s,color,False,points.tolist())

def _stamp(t):
    return f'{int(t//60):02d}:{t%60:05.2f}'

def _frame_border():
    # Same native-center polynomial as r08_optical.slopes, sampled on all edges.
    coeff=np.asarray(json.loads(CAL.read_bytes())['slope_coefficients'])
    xs,ys=np.linspace(0,W-1,19),np.linspace(0,H-1,19)
    pixel=np.vstack([np.c_[xs,ys*0],np.c_[xs*0+W-1,ys],
                     np.c_[xs[::-1],ys*0+H-1],np.c_[xs*0,ys[::-1]]])
    u,v=((pixel+.5)/[W/2,H/2]-1).T
    uv=np.column_stack([u**a*v**(d-a) for d in range(6) for a in range(d+1)])@coeff
    return np.column_stack([uv,np.ones(len(uv))])

def _model():
    root=ET.fromstring('<mujoco><compiler angle="radian" fusestatic="false"/><asset/><worldbody/></mujoco>')
    add_robot(root,[0,0],driven=True,mobile_profile=SAFETY)
    add_arm(root,tool=attach)
    for direction,tint in (('-.2 .4 -1','.56 .6 .66'),('1 -.3 -.3','.34 .38 .41')):
        ET.SubElement(root.find('worldbody'),'light',type='directional',dir=direction,
                      pos='0 0 4',diffuse=tint,specular='.08 .08 .08',castshadow='false')
    m=mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    if m.nq!=13 or [m.joint(i).name for i in range(7,13)]!=list(JOINTS):
        raise ValueError('Unexpected replay joint layout')
    m.vis.global_.offwidth,m.vis.global_.offheight=PANEL
    m.vis.quality.offsamples=4
    m.vis.headlight.ambient[:]=.47
    m.vis.headlight.diffuse[:]=.58
    m.vis.headlight.specular[:]=.15
    return m

def _projector(scene):
    a,b=scene.camera
    cam=(a.pos+b.pos)*.5
    up=a.up
    right=np.cross(a.forward,up)
    R=np.stack([right,-up,a.forward],axis=1)
    f=PANEL[1]*a.frustum_near/(a.frustum_top-a.frustum_bottom)
    def project(points):
        view=(np.asarray(points)-cam)@R
        return view[:,:2]*(f/np.maximum(view[:,2:],1e-4))+np.array(PANEL)/2,view[:,2]
    return project

def _map_xy(p):
    return np.asarray(p)*[4.85,-4.85]+[218.,183.]

def _read(f):
    return json.loads(f.read_bytes())

def _verified_z(folder,record):
    name=record['depth']
    if name!=Path(name).name or not name[:5].isdigit():
        raise ValueError('Expected indexed depth filename')
    # Common reader verifies both digests and resolves primary or paired IDs.
    # One exposure only. Never reconstruct an entire PLY to display a frame.
    z,ids=measured(folder,int(name[:5]),record)
    if z.shape!=(H,W) or np.any(z<0) or np.any(z.ravel()[ids]==0):
        raise ValueError('Invalid MR130 axial frame')
    if int(np.count_nonzero(z))!=record['valid']:
        raise ValueError('Recorded depth validity count changed')
    return z

def _palette(z):
    ramp=np.array([GOLD,MINT,(83,161,230),(55,86,155)],np.float32)
    u=3*np.clip((z-NEAR)/(FAR-NEAR),0,1)
    i=np.minimum(u.astype(np.int32),2)
    rgb=ramp[i]+(ramp[i+1]-ramp[i])*(u-i.astype(np.float32))[:,:,None]
    rgb[z==0]=INK
    return rgb.astype('u1')

def _read_depth(folder,record):
    z=_verified_z(folder,record)
    # Nearest recorded pixel. No hole fill, depth interpolation or synthetic points.
    rows=(np.arange(265)*H/265).astype(int)
    cols=(np.arange(317)*W/317).astype(int)
    z=z[np.ix_(rows,cols)]
    return pg.surfarray.make_surface(_palette(z).swapaxes(0,1))

def depth_panel(folder,record):
    """One output pixel per measured depth site. Header and scale outside raster."""
    pg.font.init()
    z=_verified_z(Path(folder),record)
    s=pg.Surface((W+80,H+224))
    s.fill(INK)
    label(s,(40,20),'BOEING 787    /    RELEASE 08    /    RECORDED SIMULATED DEPTH',24,ICE,'mono')
    label(s,(39,54),'Zivid 2+ MR130    ·    Wrist view',38,WHITE,'bold')
    label(s,(W+40,23),_stamp(record['t']),32,WHITE,'mono',True)
    accepted=record['accepted']
    decision='Registration accepted' if accepted else 'Registration rejected'
    if not accepted and record.get('reason'):
        decision+='    /    '+record['reason']
    label(s,(W+40,70),decision,
          26,MINT if accepted else GOLD,'bold',True)
    for i in range(0,H,128):
        strip=_palette(z[i:i+128])
        s.blit(pg.surfarray.make_surface(strip.swapaxes(0,1)),(40,120+i))
    pg.draw.rect(s,LINE,(39,119,W+2,H+2),1)
    label(s,(40,H+150),f'{W} × {H}    /    {record["valid"]:,} valid pixels    /    dark pixels have no depth',23,MUTED,'mono')
    label(s,(W-672,H+147),'Axial depth',24,WHITE,'bold')
    label(s,(W-512,H+150),f'{NEAR:.1f} m',24,GOLD,'mono')
    ramp=np.tile(np.linspace(NEAR,FAR,350,dtype=np.float32),(18,1))
    s.blit(pg.surfarray.make_surface(_palette(ramp).swapaxes(0,1)),(W-420,H+156))
    label(s,(W+40,H+150),f'{FAR:.1f} m',24,ICE,'mono',True)
    return s

class Replay:
    """Public .frame(seconds) returns a Pygame Surface at a real logged pose."""
    def __init__(self,motion,index):
        pg.font.init()
        self.path=Path(motion)
        self.index=Path(index)
        self.record=_read(self.path)
        self.trace=self.record['trace']
        self.times=np.array([row['time'] for row in self.trace])
        self.state=np.array([list(r['xy'])+[r['yaw']]+list(r['wheels'])+list(r['q'])
                             for r in self.trace],float)
        if (self.state.shape!=(len(self.times),13) or not len(self.trace) or
            not np.isfinite(self.times).all() or not np.isfinite(self.state).all() or
            (np.diff(self.times)<0).any()):
            raise ValueError('Expected a monotonic R08 wheel and six-axis trace')
        self.events=self.record.get('events',[])
        self.end=float(self.times[-1])
        self.frames=[]
        fusion=self.path.with_name('fusion.json')
        if fusion.exists() and self.path.name=='motion.json':
            meta=_read(fusion)
            if meta['optics_sha256']!=hashlib.sha256(CAL.read_bytes()).hexdigest():
                raise ValueError('Recorded optical calibration does not match this replay')
            self.frames=sorted(meta['frames'],key=lambda f:f['t'])
            if any(f['t']>self.end+.01 or f['t']<0 for f in self.frames):
                raise ValueError('Exposure timestamp outside the recorded run')
        with np.load(self.index,allow_pickle=False) as data:
            self.cloud=data['display']
            self.total=int(data['total'])
        if self.path.name=='motion.json':
            parent=self.path.parent
            summary=parent/'summary.json'
            if summary.is_file():
                files=_read(summary)['files']
                for artifact in (self.path,fusion,parent/'run.json'):
                    if hashlib.sha256(artifact.read_bytes()).hexdigest()!=files[artifact.name]:
                        raise ValueError('Replay file differs from seal '+artifact.name)
            if self.index.resolve()!=parent.parent.joinpath('mission.npz').resolve():
                raise ValueError('Use the matching mission.npz from this run')
            request=parent.parent/'drive-request.json'
            if request.is_file():
                pins=_read(request)['job_files']
                for name in ('mission.npz','clearance.npz'):
                    with (parent.parent/name).open('rb') as data:
                        if hashlib.file_digest(data,'sha256').hexdigest()!=pins[name]:
                            raise ValueError('Display input differs from drive request '+name)
            if _read(parent/'run.json')['points']!=self.total:
                raise ValueError('Display index count does not match the fixed record')
            observations=self.record.get('observations',[])
            if len(self.frames)!=len(observations):
                raise ValueError('Incomplete wrist observations or fusion file')
            for i,(exposure,x) in enumerate(zip(self.frames,observations)):
                if not (exposure['depth']==f'{i:05d}.z.npy' and
                        abs(x['t']-exposure['t'])<1.e-4 and
                        x['accepted']==exposure['accepted'] and x['points']==exposure['points']):
                    raise ValueError('Unmatched wrist exposure')
        if self.cloud.shape[1:]!=(3,) or not np.isfinite(self.cloud).all():
            raise ValueError('Invalid measured fixed display index')
        self.tree=cKDTree(self.cloud)
        self.stations=[]
        clear=self.index.with_name('clearance.npz')
        if clear.is_file():
            with np.load(clear,allow_pickle=False) as data:
                self.stations=json.loads(str(data['log']))
        self.overview=self._overview()
        self.rays=_frame_border()
        self.m=_model()
        self.d=mj.MjData(self.m)
        self.opts=mj.MjvOption()
        self.opts.geomgroup[:]=[0,0,0,1,0,0]
        # CPU-only inspection and native depth exports never request OpenGL.
        self.renderer=None
        self.cache=(None,None)
        self.playhead=0.
        self.playing=True
        self.speed=1.

    def update(self,elapsed_s,events=()):
        """For a host Pygame loop. Caller owns the display and event queue."""
        if not np.isfinite(elapsed_s) or elapsed_s<0:
            raise ValueError('Invalid elapsed playback time')
        for event in events:
            if event.type==pg.KEYDOWN:
                if event.key==pg.K_SPACE:
                    self.playing=not self.playing
                elif event.key in (pg.K_LEFT,pg.K_RIGHT):
                    self.playing=False
                    self.playhead+=(-1 if event.key==pg.K_LEFT else 1)
                elif event.key==pg.K_HOME:
                    self.playhead=0.
                elif event.key==pg.K_END:
                    self.playhead=self.end
                elif event.key==pg.K_e:
                    self.playing=False
                    self.playhead=next((f['t'] for f in self.frames
                                      if f['t']>self.playhead+.01),self.key_time())
                elif event.key in (pg.K_UP,pg.K_DOWN):
                    self.speed=float(np.clip(self.speed*(2 if event.key==pg.K_UP else .5),.25,16.))
            elif event.type==pg.MOUSEBUTTONDOWN and event.button==1 and abs(event.pos[1]-922)<22:
                self.playhead=self.end*(event.pos[0]-36)/1608
                self.playing=False
        if self.playing:
            self.playhead+=elapsed_s*self.speed
        self.playhead=float(np.clip(self.playhead,0.,self.end))
        if self.playhead>=self.end:
            self.playing=False
        return self.frame(self.playhead)

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer=None

    def __enter__(self):
        return self

    def __exit__(self,*args):
        self.close()

    def key_time(self):
        if self.frames:
            return next((f['t'] for f in self.frames if f['accepted']),self.frames[0]['t'])
        if self.events:
            return self.events[0]['time']
        hold=[i for i,x in enumerate(self.trace) if x['mode']=='hold']
        pick=max(hold or range(len(self.trace)),key=lambda i:np.linalg.norm(self.state[i,7:]-STOW))
        return float(self.times[pick])

    def _overview(self):
        s=pg.Surface((436,366))
        s.fill(SLATE)
        for y in range(38,339,49):
            pg.draw.line(s,(31,46,63),(24,y),(412,y))
        for x in range(24,414,49):
            pg.draw.line(s,(31,46,63),(x,8),(x,357))
        p=np.rint(_map_xy(self.cloud[:,:2])).astype(int)
        mask=((p>=0)&(p<s.get_size())).all(1)
        depth=np.zeros(s.get_size(),np.float32)
        np.maximum.at(depth,tuple(p[mask].T),self.cloud[mask,2])
        pixels=pg.surfarray.pixels3d(s)
        pixels[depth>0]=[64,105,139]+np.minimum(depth[depth>0,None]/16,1)*[93,110,111]
        del pixels
        for item in self.stations:
            x,y=_map_xy(item['xyz'][:2]).astype(int)
            pg.draw.rect(s,ICE,(x-3,y-3,7,7),1)
        return s

    def _scene(self,k):
        if self.renderer is None:
            if os.environ.get('MUJOCO_GL','').lower() in ('off','disable','disabled','0','false'):
                raise RuntimeError('3D replay requires OpenGL. Use --depth for a CPU-only recorded frame.')
            self.renderer=mj.Renderer(self.m,height=PANEL[1],width=PANEL[0])
        row=self.trace[k]
        self.d.qpos[:]=self.state[k]
        mj.mj_fwdPosition(self.m,self.d)
        cam=mj.MjvCamera()
        yaw=row['yaw']
        center=np.r_[row['xy'],0.]
        look=np.array([math.cos(yaw),math.sin(yaw),0.])
        cam.lookat[:]=center+look*.91+[0,0,1.55]
        cam.distance=4.58
        cam.elevation=-11.
        cam.azimuth=76.+math.degrees(yaw)
        self.renderer.update_scene(self.d,camera=cam,scene_option=self.opts)
        rgb=self.renderer.render()
        self.renderer.enable_depth_rendering()
        try:
            depth=self.renderer.render()
        finally:
            self.renderer.disable_depth_rendering()
        project=_projector(self.renderer.scene)
        w,h=PANEL
        canvas=pg.Surface(PANEL)
        gradient=np.linspace((16,27,42),(27,46,62),h,dtype='u1')
        pg.surfarray.pixels3d(canvas)[:]=gradient[None,:,:]
        origin=np.round(center[:2])
        for j in range(-9,10):
            for axis in (0,1):
                pts=np.zeros((2,3))
                pts[:,axis]=j*.5
                pts[:,1-axis]=[-4,4]
                pts[:,:2]+=origin
                px,z=project(pts)
                if (z>.05).all():
                    line(canvas,(42,66,84),px)
        # Clipped measured points in front of the robot. Exact display samples,
        # with depth-tested one-pixel centers and no interpolation of holes.
        ids=self.tree.query_ball_point(center+[0,0,1.5],5.2)
        points=self.cloud[ids]
        uv,z=project(points)
        mask=(z>.35)&(uv[:,0]>=0)&(uv[:,0]<w)&(uv[:,1]>=0)&(uv[:,1]<h)
        uv,z=uv[mask].astype(int),z[mask]
        visible=z<depth[uv[:,1],uv[:,0]]
        uv=uv[visible]
        # Route segment in the local crop. Playback is sampled, never extrapolated.
        xy=self.state[:k+1,:2]
        path=np.c_[xy,np.full(len(xy),.01)]
        path=path[np.linalg.norm(xy-center[:2],axis=1)<4.]
        if len(path)>1:
            coords,z1=project(path)
            line(canvas,MINT,coords[z1>.2],3)
        pix=pg.surfarray.pixels3d(canvas)
        active=depth<self.m.vis.map.zfar*self.m.stat.extent*.99
        pix.swapaxes(0,1)[active]=rgb[active]
        if len(uv):
            colors=np.clip(1-(z[visible]-1)/10,.3,1)[:,None]*[146,220,255]
            pix[tuple(uv.T)]=colors.astype('u1')
        del pix
        site=self.d.site(OPTICAL)
        corners=self.rays@site.xmat.reshape(3,3).T
        near=project(site.xpos+NEAR*corners)[0]
        far=project(site.xpos+FAR*corners)[0]
        eye=project(site.xpos[None,:])[0][0]
        for j in [0,19,38,57]:
            line(canvas,(176,141,92),[eye,near[j]])
            line(canvas,GOLD,[near[j],far[j]])
        line(canvas,GOLD,np.vstack((near,near[0])))
        line(canvas,GOLD,np.vstack((far,far[0])))
        pg.draw.circle(canvas,GOLD,eye.astype(int),5)
        for event in self.events:
            if abs(row['time']-event['time'])<.51:
                mark,z2=project(np.asarray(event['xyz'])[None,:])
                if z2[0]>0:
                    pg.draw.circle(canvas,RED,mark[0].astype(int),14,3)
        return canvas

    def frame(self,seconds=None):
        at=self.key_time() if seconds is None else float(seconds)
        if not math.isfinite(at):
            raise ValueError('Finite replay time required')
        k=int(np.clip(self.times.searchsorted(at+1.e-8,side='right')-1,0,len(self.trace)-1))
        row=self.trace[k]
        now=row['time']
        s=pg.Surface(SIZE)
        s.fill(INK)
        label(s,(34,19),'BOEING 787    /    RELEASE 08    /    ROBOT REPLAY',18,ICE,'mono')
        label(s,(33,46),'RB-KAIROS+    /    UR12e    /    Zivid 2+ MR130',31,WHITE,'bold')
        past=[f for f in self.frames if f['t']<=now+1.e-6]
        status='RECORDED MR130 DEPTH' if past else (
            'BEFORE FIRST EXPOSURE' if self.frames else 'MOTION ONLY   /   NO WRIST EXPOSURE')
        label(s,(1644,26),status,18,MINT if past else GOLD,'mono',True)
        label(s,(1644,54),f'{_stamp(now)}   /   {_stamp(self.end)}',25,WHITE,'mono',True)
        s.blit(self._scene(k),(34,108))
        pg.draw.rect(s,LINE,(34,108,*PANEL),1)
        phase={'hold':'STATIONARY','drive':'BASE TRAVEL','arm':'ARM IN MOTION','stow':'STOWED'}
        tag=phase.get(row['mode'],row['mode'].upper())
        pg.draw.rect(s,SLATE,(52,121,24+10*len(tag),32),border_radius=4)
        label(s,(64,127),tag,18,WHITE,'mono')
        pg.draw.rect(s,SLATE,(1196,108,450,425))
        label(s,(1218,123),'Measured hangar map',21,WHITE,'bold')
        s.blit(self.overview,(1203,162))
        track=_map_xy(self.state[:k+1,:2])+[1203,162]
        line(s,MINT,track,4)
        pg.draw.circle(s,MINT,track[-1].astype(int),7)
        pg.draw.circle(s,INK,track[-1].astype(int),3)
        for e in self.events:
            if e['time']<=now+.05:
                pg.draw.circle(s,RED,(_map_xy(e['xyz'][:2])+[1203,162]).astype(int),8,2)
        if self.stations:
            label(s,(1626,129),f'{len(self.stations)} P40s',16,ICE,'mono',True)
        pg.draw.rect(s,SLATE,(1196,549,450,297))
        if past:
            last=past[-1]
            cache_key=(last['depth'],last['depth_sha256'],last['pixels_sha256'])
            if self.cache[0]!=cache_key:
                self.cache=(cache_key,_read_depth(self.path.parent,last))
            label(s,(1216,559),'MR130 axial depth',20,WHITE,'bold')
            label(s,(1625,563),_stamp(last['t']),18,ICE,'mono',True)
            s.blit(pg.transform.scale(self.cache[1],(272,228)),(1217,600))
            label(s,(1500,612),'Accepted' if last['accepted'] else 'Rejected',19,
                  MINT if last['accepted'] else GOLD,'bold')
            for i,(txt,col) in enumerate([('0.8 m',GOLD),('1.43 m',MINT),('2.07 m',(83,161,230)),
                                           ('2.7 m',(55,86,155)),('Invalid',INK)]):
                pg.draw.rect(s,col,(1502,657+i*32,18,14))
                label(s,(1529,652+i*32),txt,16,MUTED)
        else:
            label(s,(1218,564),'Recorded arm joints',21,WHITE,'bold')
            label(s,(1624,569),'degrees',16,MUTED,'mono',True)
            for i,(name,value) in enumerate(zip(('Base','Shoulder','Elbow','Wrist 1','Wrist 2','Wrist 3'),row['q'])):
                y=612+36*i
                label(s,(1218,y),name,18,MUTED)
                x=1426
                pg.draw.rect(s,(48,68,87),(x-79,y+12,158,4))
                pg.draw.line(s,MUTED,(x,y+6),(x,y+20))
                raw=math.degrees(value)
                dx=round(raw*79/360)
                pg.draw.line(s,MINT,(x,y+14),(x+dx,y+14),4)
                pg.draw.circle(s,MINT,(x+dx,y+14),4)
                label(s,(1623,y),f'{raw:+.2f}°',19,WHITE,'mono',True)
        for x,c,tag in [(36,MINT,'Recorded route'),(266,ICE,'Fixed P40 returns'),
                          (517,GOLD,'Nominal MR130 field of view   ·   0.8–2.7 m')]:
            pg.draw.line(s,c,(x,879),(x+29,879),3)
            label(s,(x+40,864),tag,19,WHITE)
        n=sum(e['time']<=now+.05 for e in self.events)
        if past and not last['accepted'] and last.get('reason'):
            label(s,(914,865),last['reason'].capitalize(),18,GOLD)
        label(s,(1643,865),f'Dynamic safety events   {n}',18,RED if n else MUTED,'reg',True)
        x0,x1=36,1644
        xat=lambda t: round(x0+(x1-x0)*min(1.,t/max(.0001,self.end)))
        pg.draw.line(s,LINE,(x0,922),(x1,922),4)
        pg.draw.line(s,MINT,(x0,922),(xat(now),922),4)
        for r in self.trace:
            if r['mode']=='arm':
                x=xat(r['time'])
                pg.draw.line(s,GOLD,(x,915),(x,929),2)
        for f in self.frames:
            pg.draw.circle(s,ICE,(xat(f['t']),922),6)
        for event in self.events:
            pg.draw.line(s,RED,(xat(event['time']),911),(xat(event['time']),933),4)
        pg.draw.circle(s,WHITE,(xat(now),922),7)
        label(s,(36,939),f"Sample {k+1:,} / {len(self.trace):,}     ·     {len(self.cloud):,} fixed measurements in map",16,MUTED,'mono')
        label(s,(1644,939),'ARM MOTION' + ('    /    EXPOSURES' if self.frames else ''),17,GOLD,'mono',True)
        return s

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('motion',type=Path)
    p.add_argument('index',type=Path)
    p.add_argument('output',type=Path)
    p.add_argument('--time',type=float)
    p.add_argument('--depth',type=int,help='Zero-based exposure index for a full native depth panel')
    args=p.parse_args()
    if (args.output.suffix.lower()!='.png' or args.output.exists() or
        args.output.resolve().is_relative_to(args.motion.parent.resolve()) or
        args.output.resolve().is_relative_to(args.index.parent.resolve())):
        raise ValueError('Specify a new .png outside the run')
    with Replay(args.motion,args.index) as player:
        if args.depth is not None:
            if not 0<=args.depth<len(player.frames):
                raise ValueError('Requested exposure does not exist')
            frame=player.frames[args.depth]
            args.time=frame['t']
            panel=depth_panel(args.motion.parent,frame)
        else:
            panel=player.frame(args.time)
        pg.image.save(panel,str(args.output))
        print('Replay PNG',args.output,'seconds',args.time if args.time is not None else player.key_time(),
              'observations',len(player.frames),'events',len(player.events))

if __name__=='__main__':
    main()
