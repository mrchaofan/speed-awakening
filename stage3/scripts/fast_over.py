"""碰撞面 / 画面三角按间距取点，找落在路面上方的点（road_proof.cpp 的 Python 入口）。over(路面 n×3×3, 面 m×3×3, 外沿 b×2×3, 外沿内缩, 间距, 低, 高) → (命中面号, 点 x y z 高出, 取点总数)"""
import ctypes as ct,hashlib,os,subprocess; from pathlib import Path; import numpy as np
c=Path(__file__).with_name("road_proof.cpp"); so=Path("/tmp/sa_rp_%s.dylib"%hashlib.sha256(c.read_bytes()).hexdigest()[:12])
if not so.exists(): t=str(so)+str(os.getpid()); subprocess.run(["clang++","-O3","-std=c++17","-shared","-fPIC",str(c),"-o",t],check=True); os.replace(t,so)
fn=ct.CDLL(str(so)).over; fn.restype=ct.c_long; ptr=lambda a:a.ctypes.data_as(ct.c_void_p)
def over(T,C,B,inset,step,lo,hi,cap=4000000):
    T,C,B=[np.ascontiguousarray(x,"f8") for x in(T,C,B)]
    while True:
        oi=np.empty(cap,"i4"); ov=np.empty((cap,4)); nt=ct.c_long(); n=fn(ptr(T),ct.c_long(len(T)),ptr(C),ct.c_long(len(C)),ptr(B),ct.c_long(len(B)),*[ct.c_double(x) for x in(inset,step,lo,hi)],ct.c_long(cap),ptr(oi),ptr(ov),ct.byref(nt))
        if n<=cap: return oi[:n].copy(),ov[:n].copy(),nt.value
        cap=n+1
