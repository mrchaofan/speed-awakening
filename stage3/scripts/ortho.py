"""正交投影仪。直接光栅化读回的 GLB，保留对象索引、可见性、深度和顶点法线。"""
import ctypes as ct
from functools import lru_cache
import hashlib, os, platform, subprocess, tempfile
from pathlib import Path
from shutil import which
import numpy as np
from PIL import Image

@lru_cache(maxsize=1)
def library():
    src=Path(__file__).with_suffix('.cpp')
    name=hashlib.sha256(src.read_bytes()).hexdigest()[:12]
    lib=Path(tempfile.gettempdir())/('sa_ortho_'+name+('.dylib' if platform.system()=='Darwin' else '.so'))
    if not lib.exists():
        tmp=lib.with_name(lib.name+'.'+str(os.getpid()))
        subprocess.run([which('clang++') or 'c++','-O3','-std=c++17','-fPIC','-shared',str(src),'-o',str(tmp)],check=True)
        os.replace(tmp,lib)
    driver=ct.CDLL(str(lib))
    driver.draw.argtypes=[ct.c_int]*3+[ct.c_void_p]*7
    driver.draw.restype=None
    return driver

# glTF 已转换回米制车体局部坐标。图像从右向左的轴向反映相机站位。
VIEWS=dict(side=((1,0,0),(0,0,1)),top=((1,0,0),(0,1,0)),
           front=((0,1,0),(0,0,1)),rear=((0,-1,0),(0,0,1)))
PALETTE=dict(Background='#e5e8eb',Hood='#438ade',Fender='#f49850',Body='#bec9cf',Bumper='#a385bb',
             Glass='#374a60',Trunk='#30ada9',DoorRear='#8db662',Door='#42946c',LampF='#ffd46b',
             LampR='#da5554',PopUp='#f9ac33',Skirt='#977b69',Spoiler='#737f8e',Mirror='#929aa4',
             Floor='#393e46',Interior='#5f6772',Wheel='#3a3f48',Engine='#8e9094',FuelDoor='#92a9b6',Other='#50565e')
def category(n):
    if n.startswith(('Grille','Duct','Intake','Intercooler')):return 'Intake'
    if n in ('DoorRL','DoorRR'):return 'DoorRear'
    if n.startswith(('Window','RearVent','Quarter','FrontVent','Backglass')):return 'Glass'
    if n in ('TailgateLamp','Reflector'):return 'LampR'
    if n.startswith('Caliper'):return 'Wheel'
    return next((c for c in PALETTE if n.startswith(c)),'Other')

PALETTE['Intake']='#2c5264'

def packed(groups):
    objects=['Background']
    vs=[];ns=[];fs=[];ids=[];offset=0
    for key,batches in groups.items():
        objects.append(key)
        for _,v,n,_,f,_ in batches:
            if not len(f):continue
            vs.append(v);ns.append(n);fs.append(f+offset)
            ids.append(np.full(len(f),len(objects)-1,'i'))
            offset+=len(v)
    return np.vstack(vs),np.ascontiguousarray(np.vstack(ns),'f'),np.ascontiguousarray(np.vstack(fs),'i'),np.hstack(ids),objects

def render(data,view,size,center,ppm):
    width,height=size
    r,t=VIEWS[view] if isinstance(view,str) else view
    T=np.array([r,t,np.cross(r,t)],'f')
    T/=np.linalg.norm(T,axis=1,keepdims=True)
    V,N,F,G,objects=data
    pos=np.einsum('ij,kj->ik',V-np.array(center),T)
    pos[:,:2]=pos[:,:2]*[ppm,-ppm]+[(width-1)/2,(height-1)/2]
    depth=np.full((height,width),-100,'f')
    ids=np.zeros((height,width),'i')
    normals=np.zeros((height,width,3),'f')
    arrays=[np.ascontiguousarray(pos,'f'),N,F,G,depth,ids,normals]
    library().draw(width,height,len(F),*[a.ctypes.data_as(ct.c_void_p) for a in arrays])
    normals=np.einsum('ijk,lk->ijl',normals,T)
    normals/=np.maximum(np.linalg.norm(normals,axis=2,keepdims=True),1e-7)
    return ids,normals,depth

def colored(data,ids,normals):
    colors=np.array([list(bytes.fromhex(PALETTE[category(n)][1:])) for n in data[4]])
    x,y,z=np.moveaxis(normals,2,0)
    light=.72+.36*np.clip(.15*x+.69*y+.68*z,0,1)
    color=colors[ids]*np.where(ids>0,light,1.)[...,None]
    return Image.fromarray(np.clip(color,0,255).astype(np.uint8))
