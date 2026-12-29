"""seal_road.heights 的编译版：同样的结果（点号, 高度），快几十倍。"""
import ctypes as ct,hashlib,os,subprocess; from pathlib import Path; import numpy as np
def _lib():
    c=Path(__file__).with_suffix(".cpp"); f=Path("/tmp/sa_fh_%s.dylib"%hashlib.sha256(c.read_bytes()).hexdigest()[:12])
    if not f.exists(): t=str(f)+str(os.getpid()); subprocess.run(["clang++","-O3","-std=c++17","-shared","-fPIC",str(c),"-o",t],check=True); os.replace(t,f)
    L=ct.CDLL(str(f)); L.fh.restype=ct.c_long; L.fh.argtypes=[ct.c_void_p,ct.c_long,ct.c_void_p,ct.c_long,ct.c_double,ct.c_long,ct.c_void_p,ct.c_void_p]; return L
L=_lib()
def heights(T,P,tile=2.):
    if not len(T) or not len(P): return np.zeros(0,int),np.zeros(0)
    T=np.ascontiguousarray(T,"f8"); P=np.ascontiguousarray(P,"f8"); cap=len(P)*3+1000
    while True:
        i=np.empty(cap,"i4"); z=np.empty(cap); n=L.fh(T.ctypes.data,len(T),P.ctypes.data,len(P),tile,cap,i.ctypes.data,z.ctypes.data)
        if n>=0: return i[:n].astype(int),z[:n].copy()
        cap=-n
