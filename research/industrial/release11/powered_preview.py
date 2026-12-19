"""Headless Pygame illustration of the exact powered engineering mesh."""
import argparse
import os
from pathlib import Path

import numpy as np

os.environ.setdefault('PYGAME_HIDE_SUPPORT_PROMPT','1')
import pygame as pg

from rebuild.r11_powered_scene import head_meshes


def render(size,focus,view,scale,parts):
    s=pg.Surface(size)
    s.fill((27,38,52))
    direction=np.asarray(view,float)
    direction/=np.linalg.norm(direction)
    right=np.cross([0.,0.,1.],direction)
    right/=np.linalg.norm(right)
    up=np.cross(direction,right)
    light=np.array([.4,-.6,.7])
    light/=np.linalg.norm(light)
    triangles=[]
    z=[]
    colors=[]
    for _,rgb,mesh in parts:
        p=mesh-np.asarray(focus)
        face=np.cross(mesh[:,1]-mesh[:,0],mesh[:,2]-mesh[:,0])
        face/=np.maximum(np.linalg.norm(face,axis=1)[:,None],1.e-10)
        visible=face@direction>.0
        p=p[visible]
        illumination=.60+.40*np.maximum(0.,face[visible]@light)
        screen=np.stack((p@right,-p@up),axis=-1)*scale+np.asarray(size)/2
        triangles.append(screen)
        z.append((p@direction).mean(1))
        colors.append(np.clip(np.asarray(rgb)[None,:]*illumination[:,None],0,255).astype('u1'))
    tris=np.concatenate(triangles)
    depths=np.concatenate(z)
    palette=np.concatenate(colors)
    for idx in np.argsort(depths):
        points=tris[idx]
        if (points.max(0)<0).any() or (points.min(0)>=size).any():
            continue
        pg.draw.polygon(s,tuple(palette[idx]),np.round(points).astype(int).tolist())
    return s


def label(s,x,y,message,size=22,color=(232,239,246),bold=False):
    font=pg.font.SysFont('segoeui',size,bold=bold)
    s.blit(font.render(message,True,color),(x,y))


def main(path):
    if path.exists():
        raise FileExistsError(path)
    pg.font.init()
    canvas=pg.Surface((1600,1000))
    canvas.fill((12,20,31))
    parts=head_meshes()
    canvas.blit(render((700,780),[-.02,0.,-.70],[4.,-6.,2.5],350.,parts),(30,130))
    canvas.blit(render((810,780),[-.27,-.015,-1.45],[4.,-6.,3.],1020.,parts),(760,130))
    label(canvas,30,22,'LEICA P40 · EXTERNAL POWER ENGINEERING MODEL',20,(136,199,246),True)
    label(canvas,30,51,'GEB271 + GKL271 + GEV259',34,bold=True)
    label(canvas,30,94,'Catalog-dimensioned casings · existing GST support · assumed cable/plug envelopes',23)
    label(canvas,49,145,'Complete fixed station',20,bold=True)
    label(canvas,779,145,'Deck-resting assembly and routed harness',20,bold=True)
    label(canvas,30,932,'Cable routing nominal 1.800 m. Connector fit, bend radius and retention require physical verification.',22,(255,195,104))
    pg.image.save(canvas,str(path))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('png',type=Path)
    main(parser.parse_args().png)
