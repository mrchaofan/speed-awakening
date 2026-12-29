"""用三角网格而非包围盒检测穿插及最近点。接触线长只用于定位，不是穿透深度。"""
from pathlib import Path
import ctypes as ct, numpy as np, platform, os, subprocess,tempfile,hashlib
from functools import lru_cache
from shutil import which

@lru_cache(maxsize=1)
def library():
    cpp=Path(__file__).with_suffix('.cpp')
    name=hashlib.sha256(cpp.read_bytes()).hexdigest()[:12]
    f=Path(tempfile.gettempdir())/('sa_tri_'+name+('.dylib' if platform.system()=='Darwin' else '.so'))
    if not f.exists():
        t=f.with_name(f.name+'.'+str(os.getpid()))
        subprocess.run([which('clang++') or 'c++','-O3','-std=c++17','-fPIC','-shared',str(cpp),'-o',str(t)],check=True)
        os.replace(t,f)
    l=ct.CDLL(str(f))
    p=ct.c_void_p;n=ct.c_int
    for fun,restype,args in [(l.construct_index,p,[n,p]),(l.free_index,None,[p]),
                    (l.intersections,n,[p,n,p,p,n]),(l.surface,None,[p,n,p,p,p])]:
        fun.argtypes=args;fun.restype=restype
    return l

def packed(parts,names=None,mat=None):
    groups=[];end=[];tags=[];total=0
    for name in (parts if names is None else names):
        for m,v,n,u,f,c in parts.get(name,[]):
            if mat is not None and m not in mat:continue
            groups.append(v[f]);tags.append((str(name),str(m)))
            total+=len(f);end.append(total)
    return (np.ascontiguousarray(np.vstack(groups),float) if groups else np.empty((0,3,3))),np.array(end),tags

def positions(p,shape):
    a=np.ascontiguousarray(p,float).reshape(shape)
    if not np.isfinite(a).all():raise ValueError("不能查询非有限的几何")
    return a

class Surface:
    def __init__(self,tris):
        self.lib=library()
        a=positions(tris,(-1,3,3))
        if not len(a):raise ValueError("几何为空")
        self.handle=self.lib.construct_index(len(a),a.ctypes.data)
    def __del__(self):
        if getattr(self,'handle',None):self.lib.free_index(self.handle)
    def nearest(self,points):
        a=positions(points,(-1,3));hit=np.empty_like(a);idx=np.empty(len(a),np.int32)
        self.lib.surface(self.handle,len(a),a.ctypes.data,hit.ctypes.data,idx.ctypes.data)
        if np.any(idx<0):raise ValueError('没有找到最近三角形')
        return hit,idx
    def cut(self,tris):
        a=positions(tris,(-1,3,3));cap=1024
        while True:
            hits=np.empty(cap,dtype=[('a','i4'),('b','i4'),('p','3f8'),('q','3f8')])
            count=self.lib.intersections(self.handle,len(a),a.ctypes.data,hits.ctypes.data,cap)
            if count<=cap:return hits[:count].copy()
            cap=count

if __name__=='__main__':
    q=Surface([[[0,0,0],[0,1,0],[1,0,0]]])
    assert np.allclose(q.nearest([[.2,.2,1],[2,-.5,1]])[0],[[.2,.2,0],[1,0,0]])
    h=q.cut([[[.2,.1,-1],[.2,.1,1],[.2,.9,0]]])
    assert len(h)==1 and np.isclose(np.linalg.norm(h['p']-h['q']),.7)
    print('相交与最近点自检通过')
