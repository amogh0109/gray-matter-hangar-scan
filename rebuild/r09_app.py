"""Pygame playback of R09 recorded motion and compressed depth arrays."""
import argparse
from pathlib import Path
from unittest.mock import patch
import numpy as np
import mujoco as mj
from scipy.spatial import cKDTree
from . import r08_replay as replay
from .r09_store import measured
from .r09_runner import PREPARED,FIXED
from .r08_nav import read
from .r08_capture import digest


def powered_panel(rig):
    """Actual installed engineering geometry projected in the Pygame inspection panel."""
    from .r11_powered_scene import station_power_meshes
    from research.industrial.p40_gst import head_meshes
    from research.industrial.release11.powered_preview import render
    sid,origin,rotation=rig[0]
    origin=np.asarray(origin);rotation=np.asarray(rotation)
    pieces=[(name,color,tri@rotation.T+origin) for name,color,tri in head_meshes()]
    _,power=station_power_meshes((sid,origin,rotation))
    pieces.extend((name,color,np.asarray(mesh.triangles)) for name,color,mesh,_ in power)
    return render((436,366),origin-[0,0,.70],[4.,-6.,2.5],175.,pieces),sid


class StripReplay(replay.Replay):
    """Reuse recorded-motion drawing with R09's isolated evidence contract."""
    def __init__(self,out,prepared,*,fixed_folder=None):
        replay.pg.font.init()
        self.path=Path(out)/'motion.json'
        self.index=prepared/'mission.npz'
        self.record=read(self.path)
        request=read(Path(out)/'request.json')
        fusion=read(Path(out)/'fusion.json')
        expected_index=request['index_sha256'] if fixed_folder else request['fixed_receipt']['patch_sha256']
        if (digest(self.index)!=expected_index or
                digest(replay.CAL)!=fusion['optics_sha256']):
            raise ValueError('Changed replay inputs')
        summary=Path(out).parent/'summary.json' if fixed_folder else Path(out)/'summary.json'
        if summary.is_file():
            s=read(summary)
            if s['motion_sha256']!=digest(self.path) or s['fusion_sha256']!=digest(Path(out)/'fusion.json'):
                raise ValueError('Changed replay receipt')
        self.trace=self.record['trace']
        self.times=np.array([row['time'] for row in self.trace])
        self.state=np.array([list(r['xy'])+[r['yaw']]+list(r['wheels'])+list(r['q']) for r in self.trace],float)
        if (self.state.shape!=(len(self.times),13) or not len(self.times) or
                not np.isfinite(self.state).all() or not np.isfinite(self.times).all() or
                (np.diff(self.times)<0).any()):
            raise ValueError('Invalid replay motion trace')
        self.events=self.record.get('events',[])
        self.end=float(self.times[-1])
        self.frames=fusion['frames']
        observations=self.record['observations']
        if len(self.frames)!=len(observations):
            raise ValueError('Unmatched exposures')
        for i,(f,o) in enumerate(zip(self.frames,observations)):
            if (f['depth']!=f'{i:05d}.z.npy' or abs(f['t']-o['t'])>1.e-4 or
                    f['points']!=o['points'] or f['accepted']!=o['accepted'] or f['t']>self.end+.01):
                raise ValueError('Invalid recorded exposure')
        with np.load(self.index,allow_pickle=False) as data:
            self.cloud=data['display']
            self.total=int(data['total'])
        if self.total!=fusion['fixed_points'] or self.cloud.shape[1:]!=(3,) or not np.isfinite(self.cloud).all():
            raise ValueError('Invalid fixed display points')
        self.tree=cKDTree(self.cloud)
        if fixed_folder:
            if request['fixed_sha256']!=digest(fixed_folder/'run.json'):
                raise ValueError('Changed augmented fixed record')
            manifest=read(fixed_folder/'run.json')
            self.stations=manifest['stations']
        else:
            self.stations=read(FIXED/'combined/run.json')['stations']
            manifest={}
        self.power_panel=None
        self.show_power=False
        if manifest.get('hardware_profile')=='r11-geb271-v1':
            from .r10_web import powered_rig
            self.power_panel,self.power_sid=powered_panel(powered_rig(manifest))
        self.overview=self._overview()
        self.rays=replay._frame_border()
        self.m=replay._model()
        self.d=mj.MjData(self.m)
        self.opts=mj.MjvOption()
        self.opts.geomgroup[:]=[0,0,0,1,0,0]
        self.renderer=None
        self.cache=(None,None)
        self.playhead=0.
        self.playing=True
        self.speed=1.


def desktop(out,smoke=False,*,fixed_folder=None):
    pg=replay.pg
    label=replay.label
    powered=bool(fixed_folder and read(fixed_folder/'run.json').get('hardware_profile')=='r11-geb271-v1')
    release='RELEASE 11' if powered else ('RELEASE 10' if fixed_folder else 'RELEASE 09')
    def caption(surface,position,text,*args,**kwargs):
        return label(surface,position,text.replace('RELEASE 08',release),*args,**kwargs)
    pg.display.init()
    try:
        screen=pg.display.set_mode((1176,686),pg.HIDDEN if smoke else pg.RESIZABLE)
        pg.display.set_caption(('Release 11 powered engineering' if powered else 'Release 10 augmented fixed + strips' if fixed_folder else 'Release 09 measured strips')+
                               ' | Space to pause, E for exposure'+(' · P for powered fixture' if powered else ''))
        with patch.object(replay,'measured',measured),patch.object(replay,'label',caption):
            prepared=fixed_folder if fixed_folder else Path(read(Path(out)/'request.json').get('prepared',str(PREPARED)))
            with StripReplay(out,prepared,fixed_folder=fixed_folder) as viewer:
                clock=pg.time.Clock()
                viewer.playhead=viewer.key_time()
                viewer.playing=False
                while True:
                    elapsed=min(.5,clock.tick(20)/1000)
                    events=pg.event.get()
                    dest=pg.Rect((0,0),replay.SIZE).fit(screen.get_rect())
                    for e in events:
                        if e.type==pg.QUIT or (e.type==pg.KEYDOWN and e.key==pg.K_ESCAPE):
                            return
                        if e.type==pg.KEYDOWN and e.key==pg.K_p and viewer.power_panel is not None:
                            viewer.show_power=not viewer.show_power
                        if e.type==pg.MOUSEBUTTONDOWN:
                            e.pos=tuple((p-a)*b/max(1,c) for p,a,b,c in zip(e.pos,dest.topleft,replay.SIZE,dest.size))
                    if smoke:
                        events.append(pg.event.Event(pg.KEYDOWN,key=pg.K_e))
                    frame=viewer.update(elapsed,events)
                    if viewer.power_panel is not None and viewer.show_power:
                        frame.blit(viewer.power_panel,(1203,162))
                        label(frame,(1215,170),f'S{viewer.power_sid:02} powered assembly',20,replay.WHITE,'bold')
                        label(frame,(1215,499),'P: map  ·  nominal cable/plug envelopes',14,replay.ICE)
                    screen.fill((10,20,31))
                    screen.blit(pg.transform.smoothscale(frame,dest.size),dest)
                    pg.display.flip()
                    if smoke:
                        print(('R10' if fixed_folder else 'R09')+' Pygame replay verified',frame.get_size(),viewer.playhead)
                        return
                    if not viewer.playing:
                        pg.time.wait(60)
    finally:
        pg.display.quit()


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('out',type=Path)
    p.add_argument('--smoke',action='store_true')
    a=p.parse_args()
    desktop(a.out,a.smoke)
