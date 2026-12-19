"""Procedural scale model for the concept film. Units in metres, Z up."""
from math import pi, sin, cos
from pathlib import Path
import numpy as np
from functools import lru_cache

ROOT=Path(__file__).resolve().parents[2]
V=np.array
def move(x=0,y=0,z=0):
    m=np.eye(4);m[:3,3]=[x,y,z];return m

def rot(i,a):
    m=np.eye(4);j,k=(i+1)%3,(i+2)%3
    m[j,j]=m[k,k]=cos(a);m[j,k]=-sin(a);m[k,j]=sin(a)
    return m

def rx(a):return rot(0,a)
def ry(a):return rot(1,a)
def rz(a):return rot(2,a)

def unit(v):
    return v/np.maximum(np.linalg.norm(v,axis=-1,keepdims=True),1e-12)

def grid(x):
    a,b,c,d=x[:-1,:-1],x[1:,:-1],x[1:,1:],x[:-1,1:]
    return np.stack((a,b,c,a,c,d),axis=2).reshape(-1,x.shape[-1])

@lru_cache(None)
def rounded(size,r):
    half=V(size)/2;r=min(r,*half*.99)
    buf=[]
    for i in range(3):
        for sign in [-1,1]:
            j,k=(i+1)%3,(i+2)%3
            def ticks(h):
                if r==0:return [-h,h]
                p=np.linspace(h-r,h,4)
                return np.r_[-p[::-1],p]
            u,v=np.meshgrid(ticks(half[j]),ticks(half[k]))
            p=np.zeros(u.shape+(3,))
            p[:,:,i]=sign*half[i];p[:,:,j]=u;p[:,:,k]=v
            if r:
                base=np.clip(p,-half+r,half-r)
                n=unit(p-base);p=base+n*r
            else:
                n=np.zeros_like(p);n[:,:,i]=sign
            buf.append(grid(np.concatenate((p,n),2)))
    return np.concatenate(buf)

@lru_cache(None)
def lathe(profile,steps):
    t=np.linspace(0,2*pi,steps+1)
    axis=np.stack([np.cos(t),np.sin(t),t*0],1)
    z=V([0,0,1])
    rows=[]
    for (r,a),(q,b) in zip(profile,profile[1:]):
        n=unit((b-a)*axis+(r-q)*z)
        rows.append(grid(np.stack([np.c_[axis*r+z*a,n],np.c_[axis*q+z*b,n]])))
    return np.concatenate(rows)

def rgb(c):
    return V(list(bytes.fromhex(c)))/255

groups={}
def add(name,mesh,mat,color,kind=0):
    a=np.empty((len(mesh),10),'f')
    a[:,:3]=mesh[:,:3]@mat[:3,:3].T+mat[:3,3]
    a[:,3:6]=mesh[:,3:]@mat[:3,:3].T
    a[:,6:9]=rgb(color);a[:,9]=kind
    groups.setdefault(name,[]).append(a)

def box(p,size,c,r=0,kind=0,A=np.eye(4)):
    add(g,rounded(tuple(size),r),A@move(*p),c,kind)

def cyl(p,r,h,c,kind=0,A=np.eye(4),bevel=.001,steps=40):
    b=min(bevel,r*.35,h*.32);z=h/2
    profile=((0,-z),(r-b,-z),(r,-z+b),(r,z-b),(r-b,z),(0,z))
    add(g,lathe(profile,steps),A@move(*p),c,kind)

def stl(name):
    return np.fromfile(ROOT/'public/models'/name,offset=84,dtype='<3f4,(3,3)<f4,<u2')['f1'].copy()

def environment():
    global g
    g='bay'
    for name,col,style in [('Hangar_model.stl','53647a',2),('b787_10.stl','dbe4ec',3)]:
        mesh=stl(name)
        if style==2:mesh=mesh[mesh[:,:,2].max(axis=1)>.01]
        else:plane=mesh.copy()
        a,b,c=mesh.transpose(1,0,2)
        normals=unit(np.cross(b-a,c-a))
        if style==3:
            # Smooth the triangulated fuselage while leaving sharp edges intact.
            _,ids=np.unique(mesh.reshape(-1,3),axis=0,return_inverse=True)
            ids=ids.ravel()
            ns=np.repeat(normals,3,axis=0)
            avg=np.zeros((ids.max()+1,3))
            np.add.at(avg,ids,ns);avg=unit(avg)[ids]
            n=np.where((avg*ns).sum(1)[:,None]>.87,avg,ns)
        else:n=np.repeat(normals,3,axis=0)
        add(g,np.c_[mesh.reshape(-1,3),n],np.eye(4),col,style)
    for s in (-1,1):
        for y in range(-34,35,4):
            box((s*39.89,y,11.9),(.18,.2,23.8),'36455a')
            for z in [4.8,10.2,15.8,21.5]:
                box((s*39.85,y+1,z),(.09,2.7,.17),'d3efff',kind=4)
        for x in range(-38,39,4):
            box((x,s*35.89,11.9),(.2,.18,23.8),'36455a')
            for z in [4.8,10.2,15.8,21.5]:
                box((x+1,s*35.8,z),(2.7,.09,.17),'d3efff',kind=4)
        for y in [5,15,25]:
            for x in range(-36,37,6):
                box((x,s*y,30-y*7/36),(4.8,.36,.12),'e0f4ff',kind=4)
    g='ground'
    box((0,0,-.035),(80,72,.07),'657788',kind=1)
    return plane

dark='162431';rubber='111822';paint='e3ebef';orange='ff5919';silver='a5b6c8'
ice='64fff3';glass='071a2d'
def machine():
    global g
    g='frame'
    box((0,0,.103),(.51,.279,.115),dark,.023)
    box((0,0,.158),(.524,.284,.045),orange,.012)
    box((0,0,.184),(.542,.313,.055),paint,.02)
    box((0,0,.214),(.46,.264,.016),dark,.007)
    box((0,0,.222),(.45,.255,.009),'344555',.004)
    for a in [0,pi]:
        R=rz(a)
        box((.255,0,.104),(.03,.26,.064),rubber,.011,A=R)
        box((.271,0,.113),(.007,.169,.031),glass,.003,A=R)
        box((.275,0,.115),(.002,.134,.005),ice,.0009,4,A=R)
        for s in [-1,1]:
            box((.263,s*.105,.152),(.018,.038,.012),orange,.003,A=R)
            cyl((.214,s*.109,.228),.006,.004,silver,5,A=R,steps=8)
        for i in range(8):
            box((.122+i*.01,0,.227),(.005,.135,.002),'0c141c',.0008,A=R)
        box((0,-.154,.185),(.117,.01,.038),dark,.004,A=R)
        for i in range(5):
            box((-.037+i*.018,-.159,.186),(.011,.003,.012),orange if i<4 else ice,.001,4 if i==4 else 0,A=R)
    for sx in [-1,1]:
        for sy in [-1,1]:
            x,y=.16*sx,.189*sy
            g='frame'
            cyl((0,0,0),.034,.062,dark,A=move(x,.165*sy,.083)@rx(pi/2))
            g='wheel%d%d'%(sx,sy)
            cyl((0,0,0),.058,.046,dark,bevel=.004)
            for sign in [-1,1]:
                cyl((0,0,sign*.024),.052,.006,silver,5)
                cyl((0,0,sign*.028),.044,.005,rubber)
                cyl((0,0,sign*.032),.026,.008,orange)
                cyl((0,0,sign*.037),.013,.005,dark,steps=8)
                for j in range(6):
                    t=j*pi/3
                    cyl((.034*cos(t),.034*sin(t),sign*.031),.0034,.003,silver,5,steps=8)
            for j in range(12):
                A=rz(j*pi/6)@move(.068,0,0)@rx(sx*sy*pi/4)
                profile=((0,-.031),(.009,-.031),(.012,-.023),(.014,-.012),(.015,0),(.014,.012),(.012,.023),(.009,.031),(0,.031))
                add(g,lathe(profile,16),A,'25303a',0)
                cyl((0,0,0),.006,.069,silver,5,A,steps=12)
            g='frame'
            x=.222*sx;y=.099*sy
            cyl((x,y,.057),.026,.041,dark)
            g='feet'
            cyl((x,y,.056),.014,.057,silver,5)
            cyl((x,y,.032),.029,.012,orange)
            cyl((x,y,.0235),.030,.007,rubber)
    g='frame'
    cyl((0,0,.236),.11,.026,paint,bevel=.005,steps=72)
    cyl((0,0,.256),.094,.022,dark,steps=72)
    cyl((0,0,.269),.086,.009,orange,steps=72)
    for j in range(8):
        t=j*pi/4
        cyl((.101*cos(t),.101*sin(t),.249),.004,.004,dark,steps=6)
    for i in range(4):
        g='stage'+str(i)
        w=.118-i*.022;z=.267+i*.022
        box((0,0,z+.166),(w,w,.332),dark if i==0 else silver,.006,5 if i else 0)
        for a in (0,pi/2,pi,pi*1.5):
            box((w/2,0,z+.165),(.002,w*.5,.294),'384757',.001,A=rz(a))
            box((w/2+.001,0,z+.165),(.001,.004,.292),orange if i==0 else '8597ac',A=rz(a))
        box((0,0,z+.32),(w+.013,w+.013,.021),orange,.004)
        box((0,0,z+.331),(w+.01,w+.01,.005),rubber,.002)
    g='pan'
    cyl((0,0,-.119),.058,.024,dark,steps=64)
    cyl((0,0,-.104),.06,.009,orange,steps=64)
    cyl((0,0,-.094),.059,.013,'34485e',5,steps=64)
    box((0,0,-.085),(.085,.165,.016),dark,.006)
    for s in [-1,1]:
        box((0,s*.076,-.034),(.047,.017,.117),orange,.008)
        cyl((0,0,0),.029,.018,orange,A=move(0,s*.084,0)@rx(pi/2))
    g='tilt'
    box((0,0,0),(.089,.131,.079),paint,.013)
    box((.043,0,0),(.018,.128,.073),dark,.008)
    box((.052,0,0),(.005,.115,.056),glass,.002)
    for s in [-1,1]:
        A=move(0,s*.095,0)@rx(-s*pi/2)
        cyl((0,0,0),.021,.006,dark,A=A)
        box((.008,0,.0035),(.017,.004,.002),paint,A=A)
        A=move(.055,s*.038,0)@ry(pi/2)
        for rad,z,col,ty in [(.016,0,silver,5),(.013,.002,glass,5),(.009,.003,'09415b',5),(.004,.004,ice,4)]:
            cyl((0,0,z),rad,.002,col,ty,A)
    box((.055,0,0),(.004,.029,.022),dark,.002)
    box((.058,0,0),(.002,.024,.006),ice,.0008,4)
    for i in range(6):
        box((-.045,-.033+i*.013,0),(.002,.005,.037),rubber,.0008)
