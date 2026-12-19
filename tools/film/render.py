"""Render the local mast concept directly into a silent H.264 stream."""
from geometry import *
import moderngl as gl
import imageio_ffmpeg
from PIL import Image,ImageDraw,ImageFont
from embreex.mesh_construction import TriangleMesh
from embreex.rtcore_scene import EmbreeScene
import time, subprocess,sys

HERE=Path(__file__).resolve().parent
DEST=ROOT/'public/concept'
PRE='--preview' in sys.argv
W,H=(960,540) if PRE else (1600,900)
FPS=24
DURATION=22

def look(eye,at):
    b=unit(eye-at);r=unit(np.cross([0,0,1],b));u=np.cross(b,r)
    m=np.eye(4);m[:3,:3]=np.stack([r,u,b])
    return m@move(*-eye)
def persp(deg):
    h=1/np.tan(deg*pi/360);a=.012;b=160
    return V([[h*H/W,0,0,0],[0,h,0,0],[0,0,-(b+a)/(b-a),-2*b*a/(b-a)],[0,0,-1,0]])
def write(pr,k,m):
    pr[k].write(np.ascontiguousarray(m.T,'f').tobytes())
def smooth(t,start,end):
    s=min(1,max(0,(t-start)/(end-start)));return s*s*(3-2*s)
def pose(t):
    dy=3.8*smooth(t,3.1,8.5)
    center=V([15.,-4.45+dy,0])
    root=move(*center)
    mats={'frame':root,'ground':move(),'bay':move(),'feet':root@move(z=-.020*smooth(t,8.73,9.72))}
    for sx in [-1,1]:
        for sy in [-1,1]:
            mats['wheel%d%d'%(sx,sy)]=root@move(.16*sx,.189*sy,.083)@ry(-sx*sy*dy/.083)@rx(-pi/2)
    z=0
    for i in range(4):
        if i:z+=.249*smooth(t,10.02+.48*(i-1),12.49+.48*(i-1))
        mats['stage'+str(i)]=root@move(z=z)
    tilt=.08+1.02*smooth(t,14.2,16.05)
    yaw=-.48-.5*smooth(t,13.67,14.66)+.32*smooth(t,14.8,16.12)
    if t>16.12:
        s=smooth(t,16.12,21.62)
        yaw+=1.68*s
        tilt+=.43*sin(s*pi*1.15)-.11*s
    mats['pan']=root@move(z=.797+z)@rz(yaw)
    mats['tilt']=mats['pan']@ry(-tilt)
    return center,mats

def camera(t,c):
    if t<3.25:
        a=-1.08+.49*t/3.25
        pos=c+V([1.66*cos(a),1.66*sin(a),.71-.13*t/3.25])
        at=c+V([-.14,-.12,.39]);fov=38
    elif t<5.68:
        pos=V([38.-(t-3.25)*1.7,-22.,5.8-(t-3.25)*.78])
        at=V([6.,0.,4.05]);fov=38
    elif t<8.65:
        s=(t-5.68)/2.97
        pos=c+V([2.42,-2.6+s*.82,.42+.15*s])
        at=c+V([-.67+.29*s,-.42+.24*s,.94]);fov=43
    elif t<9.98:
        s=(t-8.65)/1.33
        pos=c+V([.74,-.33+s*.12,.099]);at=c+V([.16,-.04,.096]);fov=29
    elif t<13.62:
        s=smooth(t,9.98,13.62)
        a=-.98-.47*s
        pos=c+V([(1.98+s*1.29)*cos(a),(1.98+s*1.29)*sin(a),.55+.13*s])
        at=c+V([-.45,-.15,.44+.45*s]);fov=37
    elif t<16.12:
        s=(t-13.62)/2.5
        pos=c+V([.43-.19*s,-.47,1.66+.08*s])
        at=c+V([-.055,-.045,1.509]);fov=29
    else:
        s=(t-16.12)/5.88
        a=-.84+1.51*(1-(1-s)**1.5)
        pull=smooth(s,.40,.98)
        r=1.96+2.08*pull
        pos=c+V([cos(a)*r,sin(a)*r,1.17-.59*pull])
        at=c+V([-.04,-.17,1.89-.73*pull]);fov=40
    return pos,persp(fov)@look(pos,at)

chapters=[(0,'Telescoping scan rover','OMNIDIRECTIONAL BASE  /  TWO-AXIS HEAD'),
 (3.25,'Approach the 787','HANGAR VIEW'),
 (5.68,'Strafe with the mast down','LATERAL DRIVE'),
 (8.65,'Plant the feet','STABILIZATION'),
 (9.98,'Extend the mast','THREE NESTED STAGES'),
 (13.62,'Pan and tilt','INDEPENDENT ROTATION AXES'),
 (16.12,'Sweep the underside','ILLUSTRATIVE RAYS AND RETURNS')]

def title(index):
    _,headline,sub=chapters[index]
    im=Image.new('RGBA',(W,H))
    d=ImageDraw.Draw(im)
    def font(name,n):return ImageFont.truetype('C:/Windows/Fonts/'+name+'.ttf',round(n*W/1600))
    def txt(x,y,text,name,n,color):
        d.text((round(x*W/1600),round(y*H/900)),text,font=font(name,n),fill=color,anchor='ls')
    txt(90,70,'ROVER   /   CONCEPT','consolab',21,'#eef6ff')
    txt(1440,70,'%02d  /  07'%(index+1),'consolab',21,'#eef6ff')
    txt(64,768,sub,'consolab',21,'#ff9950')
    txt(61,833,headline,'segoeuib',49,'white')
    return ctx.texture((W,H),4,im.tobytes())

ctx=gl.create_standalone_context()
print(ctx.info['GL_RENDERER'],flush=True)
ctx.enable(gl.PROGRAM_POINT_SIZE)
scene=ctx.program(vertex_shader="""#version 330
in vec3 pos,n,c;in float k;
uniform mat4 model,vp;
out vec3 world,norm,albedo;flat out int kind;
void main(){world=(model*vec4(pos,1)).xyz;norm=mat3(model)*n;albedo=c;kind=int(k);
gl_Position=vp*vec4(world,1);}
""",fragment_shader=(HERE/'material.glsl').read_text())
depth=ctx.program(vertex_shader="""#version 330
in vec3 pos;uniform mat4 mvp;
void main(){gl_Position=mvp*vec4(pos,1);}
""",fragment_shader='#version 330\nvoid main(){}')
fx=ctx.program(vertex_shader="""#version 330
in vec3 pos;uniform mat4 vp;uniform float size;
void main(){gl_Position=vp*vec4(pos,1);gl_PointSize=size;}
""",fragment_shader="""#version 330
uniform vec4 color;uniform float size;out vec4 frag;
void main(){float a=1.;if(size>1.)a=1.-smoothstep(.22,.5,length(gl_PointCoord-.5));frag=vec4(color.rgb,color.a*a);}
""")
post=ctx.program(vertex_shader="""#version 330
out vec2 uv;
void main(){uv=vec2(gl_VertexID==1?2.:0.,gl_VertexID==2?2.:0.);gl_Position=vec4(uv*2.-1.,0.,1.);}
""",fragment_shader="""#version 330
uniform sampler2D image,caption;
uniform float progress,alpha;
in vec2 uv;out vec4 frag;
void main(){
 vec2 p=vec2(uv.x,1.-uv.y);
 vec3 col=texture(image,uv).rgb;
 col*=1.-.28*dot(p-.5,p-.5);
 col=mix(col,vec3(.012,.04,.077),.76*smoothstep(.72,1.,p.y)+.48*(1.-smoothstep(.0,.17,p.y)));
 vec4 label=texture(caption,p);
 col=mix(col,label.rgb,label.a*(p.y<.5?1.:alpha));
 if(p.x>.04&&p.x<.049&&p.y>.059&&p.y<.076)col=vec3(1.,.36,.09);
 if(p.y>.966&&p.y<.969&&p.x>.04&&p.x<.96)
    col=p.x<.04+.92*progress?vec3(1.,.39,.12):mix(col,vec3(.7,.84,.95),.26);
 frag=vec4(col,1.);
}
""")
quad=ctx.vertex_array(post,[])
labels=[title(i) for i in range(len(chapters))]
plane=environment()
machine()
raycaster=EmbreeScene()
aircraft=TriangleMesh(raycaster,plane)
models={}
for name,chunks in groups.items():
    vbo=ctx.buffer(np.concatenate(chunks).tobytes())
    models[name]=(ctx.vertex_array(scene,[(vbo,'3f 3f 3f 1f','pos','n','c','k')]),
                  ctx.vertex_array(depth,[(vbo,'3f 28x','pos')]))
ms=ctx.simple_framebuffer((W,H),samples=4)
flat=ctx.texture((W,H),4)
resolved=ctx.framebuffer(flat)
out=ctx.framebuffer(ctx.texture((W,H),4))
shadow=ctx.depth_texture((1536,1536))
shadow.repeat_x=shadow.repeat_y=False
shadow_fbo=ctx.framebuffer(depth_attachment=shadow)
scene['shadow']=0;post['image']=1;post['caption']=2
linebuf=ctx.buffer(reserve=1024*1024)
linevao=ctx.vertex_array(fx,[(linebuf,'3f','pos')])
def effects(pts,mode,color,size=1):
    linebuf.write(np.ascontiguousarray(pts,'f').tobytes())
    fx['color']=color;fx['size']=size
    linevao.render(mode,vertices=pts.size//3)

# Only the display pass touches this mesh. The dots never enter a measured cloud.
def fan(t):
    m=pose(t)[1]['tilt']
    origin=m[:3,3]+m[:3,0]*.061
    a=np.linspace(-.49,.49,81)
    rays=np.c_[np.cos(a),np.sin(a),a*0]@m[:3,:3].T
    src=np.repeat(origin[None],len(a),0)
    d=raycaster.run(src.astype('f'),rays.astype('f'),query='DISTANCE')
    assert (d>.12).all() and (d<2).all(),(t,d.min(),d.max())
    return origin,src+(d[:,None]-.003)*rays
traces=[fan(t)[1][::2] for t in np.arange(16.12,22.02,1/24)]
def render(t):
    c,mats=pose(t)
    eye,vp=camera(t,c)
    at=c+V([0.,0.,.69])
    light=np.diag([.74,.74,-.18,1])@look(at+V([.49,-.58,1])*2,at)
    ctx.enable_only(gl.DEPTH_TEST|gl.PROGRAM_POINT_SIZE)
    shadow_fbo.use();shadow_fbo.clear(depth=1)
    for k,m in mats.items():
        if k not in ('ground','bay'):
            write(depth,'mvp',light@m);models[k][1].render()
    ms.use();ms.clear(.18,.25,.32,1)
    shadow.use(0)
    write(scene,'light',light);write(scene,'vp',vp)
    scene['center']=tuple(c);scene['eye']=tuple(eye)
    for k,m in mats.items():
        write(scene,'model',m);models[k][0].render()
    if t>=16.12:
        origin,hits=fan(t)
        write(fx,'vp',vp)
        ctx.enable(gl.BLEND)
        ctx.blend_func=gl.SRC_ALPHA,gl.ONE
        ms.depth_mask=False
        scale=W/1600
        strength=smooth(t,16.12,16.5)
        effects(np.vstack((origin,hits)),gl.TRIANGLE_FAN,(.01,.72,1,.18*strength))
        effects(np.stack([np.broadcast_to(origin,hits[::4].shape),hits[::4]],1),gl.LINES,(.13,.86,1,.67*strength))
        effects(np.concatenate(traces[:1+int((t-16.12)*24)]),gl.POINTS,(.03,.8,.72,.68*strength),4*scale)
        effects(hits,gl.POINTS,(.03,.8,.86,.27*strength),12*scale)
        effects(hits,gl.POINTS,(.35,.97,1,.92*strength),4*scale)
        ms.depth_mask=True
    ctx.disable(gl.DEPTH_TEST|gl.BLEND)
    ctx.copy_framebuffer(resolved,ms)
    out.use();flat.use(1)
    i=max(i for i,ch in enumerate(chapters) if ch[0]<=t)
    labels[i].use(2)
    post['alpha']=1. if i==0 else smooth(t,chapters[i][0]-.02,chapters[i][0]+.21)
    post['progress']=t/DURATION
    quad.render(vertices=3)
    return out.read(components=3,alignment=1)

if __name__=='__main__':
    if PRE:
        for t in [1.6,4.6,6.9,9.65,11.6,13.5,14.8,16,16.9,18.45,20,21.87]:
            Image.frombytes('RGB',(W,H),render(t),'raw','RGB',0,-1).save(HERE/f'check-{t}.jpg',quality=92)
    else:
        cmd=[imageio_ffmpeg.get_ffmpeg_exe(),'-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r',str(FPS),'-i','-','-vf','vflip,scale=out_color_matrix=bt709','-c:v','libx264','-preset','fast','-crf','16','-pix_fmt','yuv420p','-colorspace','bt709','-color_primaries','bt709','-color_trc','bt709','-movflags','+faststart',str(HERE/'mast.mp4')]
        start=time.time()
        with subprocess.Popen(cmd,stdin=subprocess.PIPE) as encoder:
            for i in range(FPS*DURATION):
                t=i/FPS
                if 5.72<t<8.5:
                    # Three temporal samples across a half-frame shutter during travel.
                    exposures=[np.frombuffer(render(t+u/FPS),dtype='u1') for u in (-.18,0,.18)]
                    pixels=(exposures[0].astype('u2')+exposures[1]+exposures[2]+1)//3
                    encoder.stdin.write(pixels.astype('u1').tobytes())
                else:
                    encoder.stdin.write(render(t))
                if i%48==0:print(i,round(time.time()-start,2),flush=True)
        assert encoder.returncode==0
        (HERE/'mast.mp4').replace(DEST/'mast.mp4')
        print('Encoded',FPS*DURATION,'frames in',time.time()-start)
