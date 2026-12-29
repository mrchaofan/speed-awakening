"""全部行车线（含支路与路口连线）的路面修顺。seal_road 原来只看五条赛道，支路与路口铺面之间留有 5~40 cm 的台阶。
用法 smooth_all.py 数据目录 [-n 只统计]。就地改 city_mesh/city_inst/guards/city_move/city_path/route*/spots；护栏分级尾段原样保留。"""
import sys,os,struct,time; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np, citybin as cb, seal_road as sr
def net(p):
    b=open(p,"rb").read(); _,nr,nl,ns,nk,ng=struct.unpack_from("<4s5i",b,0); o=24+56*nr; L=[struct.unpack_from("<4i",b,o+16*i) for i in range(nl)]; o+=16*nl; S=np.frombuffer(b,"<f4",4*ns,o).reshape(-1,4)[:,:3]; o+=17*ns; K=[struct.unpack_from("<ii2f3i",b,o+28*i) for i in range(nk)]; o+=28*nk; G=np.frombuffer(b,"<f4",3*ng,o).reshape(-1,3)
    return [S[a:a+n] for _,a,n,_ in L]+[G[k[5]:k[5]+k[6]] for k in K]
def lines(D,ds=.25):
    out=[]; seen=set()
    for i,P in enumerate(net(D+"roadnet.bin")):
        P=P.astype(float); 
        if len(P)<2: continue
        s=np.r_[0,np.cumsum(np.hypot(*np.diff(P[:,:2],axis=0).T))]
        if s[-1]<3: continue
        u=np.arange(0,s[-1],ds); X=np.c_[[np.interp(u,s,P[:,k]) for k in range(3)]].T; out.append((1000+i,0,u,X))
    return out
def open_kinks(z,X=None,ds=.25):
    """开放折线：两端 1.75 m 内不判（环绕取值无意义）"""
    g,st=sr._kinks(z,X,ds); m=min(8,len(z)//2); g=g.copy(); st=st.copy(); g[:m]=g[-m:]=0; st[:m]=st[-m:]=0; return g,st
def stat(M,L):
    a=[]
    for r,o,u,X,z in profile(sr.road_tris(M),L):
        g,st=open_kinks(z,X); a+= [(X[j,0],X[j,1],z[j],g[j],st[j]) for j in np.flatnonzero((g>.03)|(st>.016)) if np.isfinite(z[j])]
    a=np.array(a) if a else np.zeros((0,5)); print("线",len(L),"缺面点",sum(int(np.isnan(p[4]).sum()) for p in profile(sr.road_tris(M),L[:40])),"突变点",len(a),"坡折最大 %.1f%%"%(a[:,3].max()*100 if len(a) else 0),"台阶最大 %.1f cm"%(a[:,4].max()*100 if len(a) else 0),">5cm",int((a[:,4]>.05).sum()),flush=True); return a
def profile(T,L):
    """与 sr.profile 相同，但所有线一次求高（原来每条线都把全图三角形重排一遍）"""
    n=np.cumsum([0]+[len(l[3]) for l in L]); P=np.vstack([l[3][:,:2] for l in L]); I,Z=sr.heights(T,P); o=np.argsort(I,kind="stable"); I,Z=I[o],Z[o]; s=np.searchsorted(I,n); out=[]
    for k,(r,q,u,X) in enumerate(L): a,b=s[k],s[k+1]; out.append((r,q,u,X,sr.follow(X,X[:,2],I[a:b]-n[k],Z[a:b])))
    return out
def main(D):
    t=time.time(); D=D.rstrip("/")+"/"; M=cb.read_mesh(D+"city_mesh.bin"); I=cb.read_inst(D+"city_inst.bin"); L=lines(D); stat(M,L)
    if "-n" in sys.argv: return
    gb=open(D+"guards.bin","rb").read(); cut=gb.rfind(b"SAGC"); tail=gb[cut:] if cut>0 else b""; base=sr.lines(D); sr._kinks,k0=sr.kinks,None; sr._p,sr.profile=sr.profile,profile; sr.lines=lambda D,**k:L if not k.get("names") else _rl(D,**k); sr.kinks=open_kinks
    Ta=sr.ground(M); Ia={k:A.copy() for k,A in I.items()}; Zs,ch=sr.smooth_roads(D,M,I); print("改动网格",len(ch),flush=True); print("重新落座",sr.reseat(Ta,Ia,M,I,Zs)) if Zs else 0; stat(M,L)
    n0=sum(len(x) for _,x in cb.read_guards(D+"guards.bin")); n1=sum(len(x) for _,x in sr.REST["G"]); assert n0==n1; sr.save_rest(D); open(D+"guards.bin","ab").write(tail); sr.profile=sr._p; sr.kinks=sr._kinks; sr.lines=_rl; print("路线高程改动",sr.fit_routes(D,D,M)); cb.write_mesh(D+"city_mesh.bin",M); cb.write_inst(D+"city_inst.bin",I)
    T=sr.road_tris(M); R=[]
    for l in open(D+"spots.txt").read().split("\n"):
        w=l.split(" ")
        if len(w)>4: J,Z=sr.heights(T,np.array([[float(w[1]),-float(w[2])]])); Z=Z[abs(Z-float(w[3]))<.6]; z=Z.max() if len(Z) else float(w[3]); print("车位",w[0],"%.3f"%(z-float(w[3]))) if abs(z-float(w[3]))>.01 else 0; w[3]="%.3f"%z
        R.append(" ".join(w))
    open(D+"spots.txt","w").write("\n".join(R)); print("用时 %.0fs"%(time.time()-t))
_rl=sr.lines; sr._kinks=sr.kinks
if __name__=="__main__": main(sys.argv[1])
