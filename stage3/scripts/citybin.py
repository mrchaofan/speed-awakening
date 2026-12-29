"""city_mesh.bin / city_inst.bin / city_move.bin / city_path.bin / guards.bin / route*.bin 的读写。单位一律保持文件里的厘米、UE 左手系；看得见的一侧 = -cross(b-a,c-a)。"""
import struct
import numpy as np
class Mesh:
    """一个网格：S = [[材质, V(n,3), N(n,3), UV(n,2), C(n,4 u1), F(m,3)], ...]"""
    __slots__=("name","col","nan","S")
    def __init__(s,name,col,nan,S=None): s.name,s.col,s.nan,s.S=name,col,nan,S or []
    def tri(s,mats=None): return np.vstack([V[F] for m,V,N,U,C,F in s.S if mats is None or m in mats] or [np.zeros((0,3,3),"f4")])
    def add(s,mat,V,F,N=None,U=None,C=(255,255,255,255)):
        """追加三角形；同材质并入同一段。不给法线时按面取平面法线（拆顶点）"""
        V=np.asarray(V,float).reshape(-1,3); F=np.asarray(F,int).reshape(-1,3); C=np.broadcast_to(np.asarray(C,"u1"),(len(V),4)); U=np.zeros((len(V),2)) if U is None else np.asarray(U,float)
        if N is None: i=F.ravel(); V,U,C=V[i],U[i],C[i]; F=np.arange(len(i)).reshape(-1,3); n=face(V,F); N=np.repeat(n/np.maximum(np.linalg.norm(n,axis=1),1e-9)[:,None],3,0)
        for q in s.S:
            if q[0]==mat: o=len(q[1]); q[1]=np.vstack([q[1],V.astype("f4")]); q[2]=np.vstack([q[2],np.asarray(N,"f4")]); q[3]=np.vstack([q[3],U.astype("f4")]); q[4]=np.vstack([q[4],C]); q[5]=np.vstack([q[5],(F+o).astype("i4")]); return s
        s.S.append([mat,V.astype("f4"),np.asarray(N,"f4"),U.astype("f4"),np.array(C,"u1"),F.astype("i4")]); return s
def face(V,F): V=np.asarray(V,float); return -np.cross(V[F[:,1]]-V[F[:,0]],V[F[:,2]]-V[F[:,0]])
def read_mesh(p):
    b=open(p,"rb").read(); assert b[:4]==b"SAM1"; o=8; M={}
    for _ in range(struct.unpack_from("<i",b,4)[0]):
        nm=b[o:o+48].split(b"\0")[0].decode(); col,nan,ns=struct.unpack_from("<iii",b,o+48); o+=60; q=Mesh(nm,col,nan)
        for _ in range(ns):
            mt=b[o:o+48].split(b"\0")[0].decode(); nv,nt=struct.unpack_from("<ii",b,o+48); o+=56; g=lambda t,k,off:np.frombuffer(b,t,nv*k,o+off).reshape(-1,k)
            q.S.append([mt,g("<f4",3,0),g("<f4",3,12*nv),g("<f4",2,24*nv),g("u1",4,32*nv),np.frombuffer(b,"<i4",nt*3,o+36*nv).reshape(-1,3)]); o+=36*nv+12*nt
        M[nm]=q
    return M
def write_mesh(p,M):
    with open(p,"wb") as f:
        f.write(struct.pack("<4si",b"SAM1",len(M)))
        for q in M.values():
            f.write(struct.pack("<48siii",q.name.encode(),q.col,q.nan,len(q.S)))
            for m,V,N,U,C,F in q.S: f.write(struct.pack("<48sii",m.encode(),len(V),len(F))); [f.write(np.ascontiguousarray(x,t).tobytes()) for x,t in((V,"<f4"),(N,"<f4"),(U,"<f4"),(C,"u1"),(F,"<i4"))]
def write_static(D,M):
    """按当前网格重写 city_static.txt：W_/C_/L_/S_ 网格全部列出；旧文件里已是 0（关碰撞）的同名网格保留 0，其余取网格 col（与 make_city.py 烘焙后重写规则一致）。"""
    import os; q=D+"city_static.txt"; off={l.split()[0] for l in open(q).read().split("\n") if l.endswith(" 0")} if os.path.exists(q) else set()
    out=["%s %d"%(k,0 if (k in off and not k.startswith("C_")) or m.col!=1 else 1) for k,m in M.items() if k[:2] in("W_","C_","L_","S_") and k not in("S_h","S_v")]
    open(q,"w").write("\n".join(out)); return len(out)
def read_inst(p):
    """{名: N×11 [x y z yaw pitch sx sy sz r g b]}，角度为度"""
    b=open(p,"rb").read(); assert b[:4]==b"SAI1"; o=8; I={}
    for _ in range(struct.unpack_from("<i",b,4)[0]): nm=b[o:o+48].split(b"\0")[0].decode(); k,=struct.unpack_from("<i",b,o+48); I[nm]=np.frombuffer(b,"<f4",k*11,o+52).reshape(-1,11).copy(); o+=52+44*k
    return I
def write_inst(p,I):
    with open(p,"wb") as f: f.write(struct.pack("<4si",b"SAI1",len(I))); [f.write(struct.pack("<48si",k.encode(),len(A))+A.astype("<f4").tobytes()) for k,A in I.items()]
def read_route(p): b=open(p,"rb").read(); assert b[:4]==b"SAR1"; return np.frombuffer(b,"<f4",struct.unpack_from("<i",b,4)[0]*5,8).reshape(-1,5).copy()
def write_route(p,A): open(p,"wb").write(struct.pack("<4si",b"SAR1",len(A))+A.astype("<f4").tobytes())
def read_move(p):
    b=open(p,"rb").read(); nl,nt=struct.unpack_from("<ii",b,4); o=12; L=[]
    for _ in range(nl): n,=struct.unpack_from("<i",b,o); L.append(np.frombuffer(b,"<f4",3*n,o+4).reshape(n,3).copy()); o+=4+12*n
    return L,b[o:],nt                                              # 车辆与行人条目按原字节保留；里程按路线长度重算见 seal_city
def write_move(p,L,tail,nt):
    with open(p,"wb") as f: f.write(struct.pack("<4sii",b"SAV1",len(L),nt)); [f.write(struct.pack("<i",len(q))+q.astype("<f4").tobytes()) for q in L]; f.write(tail)
def read_guards(p):
    b=open(p,"rb").read(); assert b[:4]==b"SAGD"; o=8; G=[]
    for _ in range(struct.unpack_from("<i",b,4)[0]):
        nm=b[o:o+32].split(b"\0")[0].decode(); ns,=struct.unpack_from("<i",b,o+32); o+=36; L=[]
        for _ in range(ns): k,=struct.unpack_from("<i",b,o); L.append(np.frombuffer(b,"<f4",5*k,o+4).reshape(-1,5).copy()); o+=4+20*k
        G.append((nm,L))
    return G
def write_guards(p,G):
    with open(p,"wb") as f:
        f.write(struct.pack("<4si",b"SAGD",len(G)))
        for nm,L in G: f.write(struct.pack("<32si",nm.encode(),len(L))); [f.write(struct.pack("<i",len(q))+q.astype("<f4").tobytes()) for q in L]
def xform(A):
    """实例 → 3×4 矩阵（FRotator(pitch,yaw,0) 与缩放）"""
    y,p=np.radians(A[:,3]),np.radians(A[:,4]); cy,sy,cp,sp=np.cos(y),np.sin(y),np.cos(p),np.sin(p); z=np.zeros(len(A)); X=np.stack([cp*cy,cp*sy,sp],1)*A[:,5:6]; Y=np.stack([-sy,cy,z],1)*A[:,6:7]; Z=np.stack([-sp*cy,-sp*sy,cp],1)*A[:,7:8]; return np.concatenate([np.stack([X,Y,Z],2),A[:,:3,None]],2)
