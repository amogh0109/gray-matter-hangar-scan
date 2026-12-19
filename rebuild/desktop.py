"""Pygame event loop with a PyOpenGL display of recorded measurements and MuJoCo geometry."""
import math
import io
from bisect import bisect_right
from pathlib import Path
from queue import SimpleQueue
import secrets
import threading

import numpy as np
import pygame as pg
from OpenGL import GL as gl, GLU
import trimesh

from .display import guides, meshes
from .runner import REFERENCE,SAFETY,mobile_settings,AIRCRAFT, HANGAR, PROFILES, RUNS, read_json, isolated_run, storage

MINT = (91,244,209)
AMBER = (253,187,90)
RED = (255,85,98)


def draw(vertices, mode, color, size=1):
    vertices = np.ascontiguousarray(vertices, np.float32).reshape(-1,3)
    if not len(vertices):
        return
    colored = isinstance(color,np.ndarray)
    if colored:
        gl.glEnableClientState(gl.GL_COLOR_ARRAY)
        gl.glColorPointerub(color)
    else:
        gl.glColor3ub(*color)
    gl.glEnableClientState(gl.GL_VERTEX_ARRAY)
    gl.glVertexPointerf(vertices)
    gl.glPointSize(size)
    gl.glDrawArrays(mode,0,len(vertices))
    gl.glDisableClientState(gl.GL_VERTEX_ARRAY)
    if colored:
        gl.glDisableClientState(gl.GL_COLOR_ARRAY)


def compile_model(name,hardware=None):
    result = []
    parts=list(meshes(name))
    layer=(hardware or {}).get("filter_mesh")
    if layer:
        triangles=np.asarray(layer["vertices"],np.float32)[layer["faces"]]
        parts.append((layer["name"],[31,15,28],[0,0,0],triangles))
    for key, color, pivot, verts in parts:
        t = verts.reshape(-1,3,3)
        n = np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0])
        n /= np.maximum(np.linalg.norm(n,axis=1,keepdims=True),1e-12)
        normals = np.repeat(n,3,axis=0).astype(np.float32)
        number = gl.glGenLists(1)
        gl.glEnableClientState(gl.GL_NORMAL_ARRAY)
        gl.glNormalPointerf(normals)
        gl.glNewList(number,gl.GL_COMPILE)
        draw(verts,gl.GL_TRIANGLES,color)
        gl.glEndList()
        gl.glDisableClientState(gl.GL_NORMAL_ARRAY)
        result.append((number,key,pivot))
    return result


def product(parts, angles=None):
    gl.glEnable(gl.GL_LIGHTING)
    for number,key,pivot in parts:
        gl.glPushMatrix()
        gl.glTranslated(*pivot)
        gl.glRotated(math.degrees((angles or {}).get(key,0)),0,1,0)
        gl.glCallList(number)
        gl.glPopMatrix()
    gl.glDisable(gl.GL_LIGHTING)


class Inspector:
    def __init__(self, replay=None,mobile_profile=REFERENCE,depth_noise_profile="legacy"):
        self.next_noise=depth_noise_profile
        self.selection=mobile_profile
        self.layout = guides()
        self.models = {}
        self.rover_model = None
        mesh = trimesh.load_mesh(HANGAR)
        self.structure = mesh.vertices[mesh.face_adjacency_edges[mesh.face_adjacency_angles>.3]]
        self.grid = [[[x,-36,0],[x,36,0]] for x in range(-40,41,4)]
        self.grid += [[[-40,y,0],[40,y,0]] for y in range(-36,37,4)]
        self.show_fov = self.show_wall = self.show_path = True
        if replay:
            self.load(replay)
        else:
            self.reset()

    def instrument(self,leica,layout):
        from .p40_trial import SUPPORTED
        self.gst=layout in SUPPORTED
        self.leica=leica
        key="p40-gst" if self.gst else "p40" if leica else "scanner"
        if key not in self.models:
            self.models[key]=compile_model(key)
        self.station_model=self.models[key]
        self.fixed_guide=self.layout["p40" if leica else "fixed"]

    def reset(self, scan=None):
        from .scene_layout import stations,name
        from .p40_trial import is_trial
        from .p40_trial import MODEL
        self.noise=self.next_noise if scan is None else scan.get("depth_noise_profile","legacy")
        self.energy_line=""
        self.camera_model=mobile_settings(self.selection if scan is None else scan.get("mobile_profile",REFERENCE),self.noise)["variant"]
        if scan is None:
            self.instrument(is_trial(name()),name())
            self.stations = stations()
        else:
            self.instrument(scan.get("model")==MODEL,scan.get("layout"))
            self.stations = scan["stations"] or stations(scan.get("layout","raised-nine"))
        self.cloud = np.empty((0,3))
        self.colors = MINT
        self.mobile_cloud = np.empty((0,3))
        self.revisions = []
        self.directory = None
        self.images = []
        self.image_times = []
        self.image = self.last_file = None
        self.contacts, self.frames, self.planned, self.fids = [],[],[],[]
        self.holds = []
        self.launch = None
        self.motion = ""
        self.timing=""
        self.seats=[]
        self.raw_seating=0
        self.message = "Drop a world-frame STL here" + ("  /  Enter scans the supplied 787" if AIRCRAFT.is_file() else "")
        self.detail = f"Nominal placement   |   {name()}   |   {len(self.stations)} stations"
        self.playing = False
        self.index = self.contact = 0
        self.focus("home")

    def load(self, out):
        report,scan = [read_json(out / n) for n in ("summary.json","run.json")]
        self.reset(scan)
        self.directory = out
        if report.get("energy_sha256"):
            energy=read_json(out/"energy.json")
            budget=energy.get("mission_budget")
            secs=f"{budget['accounted_powered_s']:.1f}s all on" if budget else "See energy.json"
            self.energy_line=f"   /   {secs}   /   {energy['status']}"
        if self.gst:
            installation=read_json(out/"physics-seating.json")
            self.seats=installation["planned_seating"]
            self.raw_seating=len(installation["raw_events"])
        if report.get("camera_frames"):
            self.images = read_json(out/"camera/index.json")["frames"]
            self.image_times = [im["t"] for im in self.images]
        if report.get("mobile_points"):
            self.mobile_cloud = np.fromfile(out/"mobile.bin","<f4").reshape(-1,3)
        self.contacts = list(scan["collisions"])
        self.fids = scan["fiducials"]
        if not report.get("stopped"):
            self.stations = scan["stations"]
            self.cloud = np.fromfile(out/"display.bin","<f4").reshape(-1,3)
            if len(self.cloud):
                z=self.cloud[:,2]
                h=np.clip((z-z.min())/max(.001,np.ptp(z)),0,1)[:,None]
                self.colors=(np.array([33,114,169])+h*np.array([128,140,45])).astype(np.uint8)
            mobile = read_json(out/"mobile.json")
            self.frames = mobile.get("trajectory",[])
            cycle=scan.get("acquisition",{}).get("sample_time_estimate_s")
            if self.leica and cycle and mobile.get("duration_s"):
                self.timing=f"Estimated sweep {cycle} s + rover {mobile['duration_s']:.1f} s   /   {cycle+mobile['duration_s']:.1f} s"
            self.revisions = mobile.get("replans",[])
            self.launch = mobile.get("launch")
            self.planned = [[x,y,.04] for x,y in mobile["path"]]
            self.contacts.extend(mobile["collisions"])
            self.holds = mobile.get("hull_stops",[])
            if "executed_distance_m" in mobile:
                self.motion = (f"{mobile['executed_distance_m']:.2f} m   /   {mobile['duration_s']:.1f} s   /   "
                               f"{len(mobile['visited'])} of {len(mobile['stops'])} stops   /   {mobile['points']} mobile points")
            if self.launch:
                for number,_,_ in self.rover_model or []:
                    gl.glDeleteLists(number,1)
                self.rover_model = compile_model("rover",mobile.get("mobile_hardware"))
        self.message = report["scan"] + "  /  " + report["mobile"]
        mode = scan.get("profile","stopped")
        self.detail = f"Replay   /   {mode}   |   {report.get('merged_points',report['points']):,} returns   |   {len(self.contacts)} collisions   |   {out.name}"
        if self.contacts:
            self.focus("contact")

    def onboard(self, live):
        if not self.directory:
            return
        camera = self.directory / "camera"
        if live:
            try:
                entry = read_json(camera / "latest.json")
            except (OSError,ValueError):
                return
        elif self.images:
            entry = self.images[max(0,bisect_right(self.image_times,self.t)-1)]
        else:
            return
        if entry["file"] != self.last_file:
            self.image = pg.image.load(io.BytesIO((camera / entry["file"]).read_bytes()),"frame.jpg")
            self.last_file = entry["file"]
            self.image_t = entry["t"]
            return True

    @property
    def t(self):
        return self.frames[self.index]["time"] if self.frames else 0

    def pose(self):
        if not self.frames:
            return self.launch,0,[]
        p = self.frames[self.index]
        return p["xy"],p["yaw"],p["wheels"]

    def focus(self, view):
        self.view = view
        center = [0,0,7]
        self.radius,self.yaw,self.tilt = 146,-.97,.54
        if view=="top":
            self.tilt,self.yaw,self.radius = 1.569,-math.pi/2,118
        if view.startswith("S"):
            target=next((s for s in self.stations if s["id"]==int(view[1:])),None)
            if target is None:
                return self.focus("home")
            center = target["xyz"]
            self.radius = .58
            if self.leica:
                center=np.array(center)-[0,0,.05]
                self.radius=.95
            if self.gst:
                center=np.array(target["xyz"])-[0,0,.76]
                self.radius=3.25
        if view=="rover" and self.launch:
            center = [*self.pose()[0],.34]
            self.radius = 2
        if view=="cloud" and len(self.cloud):
            center = (self.cloud.max(0)+self.cloud.min(0))*.5
            self.radius = max(1,np.linalg.norm(np.ptp(self.cloud,axis=0))*1.42)
        if view=="contact" and self.contacts:
            center = self.contacts[self.contact]["xyz"]
            self.radius = 2
        self.center = np.asarray(center,float)

    def render(self, width, height):
        gl.glClear(gl.GL_COLOR_BUFFER_BIT|gl.GL_DEPTH_BUFFER_BIT)
        gl.glMatrixMode(gl.GL_PROJECTION)
        gl.glLoadIdentity()
        GLU.gluPerspective(44,width/height,.01,600)
        gl.glMatrixMode(gl.GL_MODELVIEW)
        gl.glLoadIdentity()
        a,b = self.yaw,self.tilt
        if self.view=="rover" and self.launch:
            self.center[:2] = self.pose()[0]
        vec = [math.cos(a)*math.cos(b),math.sin(a)*math.cos(b),math.sin(b)]
        GLU.gluLookAt(*(self.center+self.radius*np.array(vec)),*self.center,0,0,1)
        draw(self.grid,gl.GL_LINES,(32,55,72))
        if self.show_wall:
            draw(self.structure,gl.GL_LINES,(65,87,104))
        for s in self.stations:
            gl.glPushMatrix()
            gl.glTranslated(*s["xyz"])
            if "rotation" in s and not self.gst:
                matrix = np.eye(4)
                matrix[:3,:3] = s["rotation"]
                gl.glMultMatrixd(matrix.T.copy())
            elif s["inverted"]:
                gl.glRotated(180,1,0,0)
            product(self.station_model)
            if self.show_fov:
                draw(self.fixed_guide,gl.GL_LINES,(35,119,120))
            gl.glPopMatrix()
            if self.show_fov and self.view==f"S{s['id']:02}" and s.get("lines"):
                draw([[s["xyz"],end] for end in s["lines"]],gl.GL_LINES,(66,65,48))
        if self.show_path:
            draw(self.planned,gl.GL_LINE_STRIP,AMBER)
            draw([[*p["xy"],.06] for p in self.frames],gl.GL_LINE_STRIP,(112,178,255))
        if self.launch:
            xy,yaw,wheels=self.pose()
            gl.glPushMatrix()
            gl.glTranslated(*xy,0)
            gl.glRotated(math.degrees(yaw),0,0,1)
            product(self.rover_model,dict(zip(self.layout["wheels"],wheels)))
            if self.show_fov and self.frames:
                draw(self.layout["rover"],gl.GL_LINES,(60,138,200))
                draw(self.layout["acquisition"],gl.GL_LINES,(192,125,247))
            gl.glPopMatrix()
        draw(self.cloud,gl.GL_POINTS,self.colors,1.25 if len(self.cloud)>80000 else 2.4)
        draw(self.mobile_cloud,gl.GL_POINTS,(255,131,206),1.7)
        draw(self.fids,gl.GL_POINTS,(222,145,255),8)
        gl.glDisable(gl.GL_DEPTH_TEST)
        if self.show_path and self.view in ("top","home"):
            draw(self.planned,gl.GL_LINE_STRIP,AMBER)
            draw([[*p["xy"],.06] for p in self.frames],gl.GL_LINE_STRIP,(121,175,255))
            if self.frames:
                draw([[*self.pose()[0],.08]],gl.GL_POINTS,(255,255,255),7)
        if self.show_path:
            active = next((r for r in reversed(self.revisions) if r["time"]<=self.t),None)
            if active:
                draw([[x,y,.09] for x,y in active["path"]],gl.GL_LINE_STRIP,(255,232,96))
        draw([c["xyz"] for c in self.contacts],gl.GL_POINTS,RED,14)
        draw([c["xyz"] for c in self.seats],gl.GL_POINTS,MINT,4)
        draw([c["xyz"] for c in self.holds],gl.GL_POINTS,AMBER,12)
        gl.glEnable(gl.GL_DEPTH_TEST)


def desktop(replay=None, view="home", snapshot=None, profile="preview", at=0,mobile_profile=REFERENCE,depth_noise_profile="legacy"):
    pg.display.init()
    pg.font.init()
    pg.display.set_caption("Hangar  /  MuJoCo scan lab")
    width,height=1180,740
    pg.display.set_mode((width,height),pg.OPENGL|pg.DOUBLEBUF)
    font = pg.font.SysFont("segoeui",17)
    gl.glClearColor(.042,.075,.11,1)
    for flag in (gl.GL_DEPTH_TEST,gl.GL_COLOR_MATERIAL,gl.GL_LIGHT0):
        gl.glEnable(flag)
    gl.glLightModelfv(gl.GL_LIGHT_MODEL_AMBIENT,[.55,.55,.55,1])
    gl.glLightfv(gl.GL_LIGHT0,gl.GL_POSITION,[.25,.5,.95,0])
    ui = Inspector(replay,mobile_profile,depth_noise_profile)
    if replay:
        ui.index=max(0,bisect_right([p["time"] for p in ui.frames],at)-1)
    ui.focus(view)
    updates = SimpleQueue()
    clock=pg.time.Clock()
    busy=False
    speed=1
    dirty=True

    camera_size=1
    next_poll=0

    def submit(source,out):
        try:
            isolated_run(source,out,updates.put,profile=profile,mobile_profile=ui.selection,depth_noise_profile=ui.next_noise)
            print(out,flush=True)
            updates.put(out)
        except Exception as error:
            updates.put(error)

    def label(text,y,color=(217,231,239),x=18):
        image=font.render(text,True,color,(11,20,30))
        gl.glWindowPos2i(x,height-y-image.get_height())
        gl.glDrawPixels(*image.get_size(),gl.GL_RGBA,gl.GL_UNSIGNED_BYTE,pg.image.tobytes(image,"RGBA",True))

    while True:
        dt=clock.tick(40)/1000
        for ev in pg.event.get():
            dirty=True
            if ev.type==pg.QUIT or (ev.type==pg.KEYDOWN and ev.key==pg.K_ESCAPE):
                pg.quit()
                return
            if ev.type==pg.MOUSEMOTION and ev.buttons[0]:
                ui.yaw-=ev.rel[0]*.008
                ui.tilt=np.clip(ui.tilt+ev.rel[1]*.008,-1.56,1.56)
            if ev.type==pg.MOUSEWHEEL:
                ui.radius=np.clip(ui.radius*.85**ev.y,.13,245.)
            if ev.type==pg.DROPFILE or (ev.type==pg.KEYDOWN and ev.key==pg.K_RETURN):
                if not busy:
                    if ev.type==pg.KEYDOWN and not AIRCRAFT.is_file():
                        ui.message="Drop an STL or provision the optional sample first."
                        continue
                    ui.reset()
                    busy=True
                    source=Path(ev.file) if ev.type==pg.DROPFILE else AIRCRAFT
                    ui.directory=storage(profile)/secrets.token_hex(12)
                    ui.message="Starting survey"
                    threading.Thread(target=submit,args=(source,ui.directory)).start()
            if ev.type==pg.KEYDOWN:
                key=pg.key.name(ev.key)

                if key=="m" and not busy:
                    ui.selection=REFERENCE if ui.selection==SAFETY else SAFETY
                    ui.next_noise="legacy"
                    if ui.directory is None:
                        ui.noise=ui.next_noise
                        ui.camera_model=mobile_settings(ui.selection)["variant"]
                    ui.message="Next scan  /  "+ui.selection
                if key=="g" and not busy and ui.selection==SAFETY and profile=="1/1":
                    ui.next_noise="legacy" if ui.next_noise!="legacy" else "d435f-envelope-v1"
                    if ui.directory is None:ui.noise=ui.next_noise
                    ui.message="Next scan  /  "+ui.selection+"  /  "+ui.next_noise
                if key=="b":camera_size=(camera_size+1)%3
                if key=="v":speed={1:4,4:16,16:1}[speed]
                for k,attr in (("f","show_fov"),("p","show_path"),("h","show_wall")):
                    if key==k:setattr(ui,attr,not getattr(ui,attr))
                if key in "123456789" and len(key)==1:ui.focus("S0"+key)
                if key=="n":
                    ids=[f"S{s['id']:02}" for s in ui.stations]
                    if ids:ui.focus(ids[(ids.index(ui.view)+1)%len(ids)] if ui.view in ids else ids[0])
                if key in ("0","t","r","c"):ui.focus({"0":"home","t":"top","r":"rover","c":"cloud"}[key])
                if key=="x" and ui.contacts:
                    if ui.view=="contact":ui.contact=(ui.contact+1)%len(ui.contacts)
                    ui.focus("contact")
                if key in ("left","right") and ui.frames:
                    ui.playing=False
                    t=ui.t+(1 if key=="right" else -1)
                    ui.index=max(0,bisect_right([p["time"] for p in ui.frames],t)-1)
                if key=="space" and len(ui.frames)>1:
                    if ui.index==len(ui.frames)-1:ui.index=0
                    ui.playing=not ui.playing
                    elapsed=ui.frames[ui.index]["time"]
        while not updates.empty():
            update=updates.get()
            dirty=True
            if isinstance(update,Path):
                ui.load(update)
                busy=False
            elif isinstance(update,Exception):
                ui.message=str(update)
                ui.image=None
                busy=False
            else:ui.message=str(update)
        if ui.playing:
            elapsed+=dt*speed
            while ui.index+1<len(ui.frames) and ui.frames[ui.index+1]["time"]<=elapsed:ui.index+=1
            ui.playing=ui.index+1<len(ui.frames)
            dirty=True
        if camera_size and (not busy or pg.time.get_ticks()>=next_poll):
            if busy:next_poll=pg.time.get_ticks()+160
            if ui.onboard(busy):dirty=True
        if not dirty:continue
        ui.render(width,height)
        gl.glDisable(gl.GL_DEPTH_TEST)
        label("HANGAR    /    MUJOCO    +    PYGAME      •      "+ui.view.upper()+"      /      "+ui.detail,15,MINT)
        label(ui.message,42)
        quality={"preview":"reduced, stride 4","medium":"reduced, stride 2"}.get(profile,"native grid")
        label(ui.timing or f"Next scan   /   {profile}  ({quality})    /    M  {ui.camera_model}",69,AMBER)
        if ui.frames and ui.show_fov and ui.view=="rover" and camera_size!=2:
            label(f"S300    270° acquired incl. purple edges   /   240° blue navigation    •    {ui.camera_model}    87° × 58°",123,MINT)
        if camera_size and ui.image is not None:
            w,h=ui.image.get_size()
            scale=min((380 if camera_size==1 else 960)/w,(height-265)/h)
            w,h=round(w*scale),round(h*scale)
            frame=pg.transform.smoothscale(ui.image,(w,h))
            x=width-w-18 if camera_size==1 else (width-w)//2
            label(("Latest" if busy else "Replay")+f"   /   {ui.camera_model} sim    {ui.image_t:.1f} s    •    B  Size or hide",123,MINT,x)
            gl.glWindowPos2i(x,height-h-150)
            gl.glDrawPixels(w,h,gl.GL_RGBA,gl.GL_UNSIGNED_BYTE,pg.image.tobytes(frame,"RGBA",True))
        label(f"G  Depth  /  {ui.noise}"+ui.energy_line,height-126,AMBER)
        if ui.motion:
            t=ui.frames[ui.index]["time"] if ui.frames else 0
            active=sum(r["time"]<=t for r in ui.revisions)
            decision=f"   /   Plan {active} of {len(ui.revisions)}" if ui.revisions else ""
            label(f"V  {speed}x   /   {t:.1f} s      |      {ui.motion}{decision}",height-97,MINT)
        if ui.contacts:
            c=ui.contacts[ui.contact]
            label(f"Contact {c['time']:.3f} s   "+ "  /  ".join(c["parts"]),96,RED)
        elif ui.holds:
            c=ui.holds[0]
            label(f"Unconfirmed hull stop {c['time']:.3f} s   "+ "  /  ".join(c["parts"]),96,AMBER)
        elif ui.seats:
            label(f"GST120-9    /    {len(ui.seats)} planned foot contacts    /    {ui.raw_seating} raw intersections    /    Mint markers",96,MINT)
        if ui.view=="rover" and not ui.frames:
            label("No executed motion. Nominal staging only.",123,AMBER)
        label("Amber plan   /   Blue travel   /   Pink mobile points   /   Red contacts      •      F  Sensor FOV    P  Paths    H  Structure    X  Contact",height-68)
        label("Drag  Orbit     Scroll  Zoom     0  Reset     N  Stations     T  Top     C  Cloud     R  Rover     Space  Play     ← →  Seek     Enter  Scan 787     Esc  Exit",height-38)
        gl.glEnable(gl.GL_DEPTH_TEST)
        if snapshot:
            pixels=gl.glReadPixels(0,0,width,height,gl.GL_RGB,gl.GL_UNSIGNED_BYTE)
            pg.image.save(pg.image.frombytes(pixels,(width,height),"RGB",True),snapshot)
            pg.quit()
            return
        pg.display.flip()
        dirty=False

