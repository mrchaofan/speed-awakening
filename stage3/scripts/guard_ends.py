"""护栏接缝测试用例：连续碰撞墙的两端，车以 10° 贴向护栏、在接缝前 1–6 m 触墙，沿两个方向各来一次。
输出 每行 x y z 朝向(度) 类型(0 接着原护栏 1 护栏尽头)。用法 guard_ends.py 数据目录 输出 [每类上限]"""
import struct,sys,numpy as np; from scipy.spatial import cKDTree
def load(D):
    g=open(D+'guards.bin','rb').read(); o=4; ng=struct.unpack_from('<i',g,o)[0]; o+=4; C=[]; H=[]
    for _ in range(ng):
        nm=g[o:o+32].split(b'\0')[0].decode(); k=struct.unpack_from('<i',g,o+32)[0]; o+=36; q=[]
        for _ in range(k): m=struct.unpack_from('<i',g,o)[0]; o+=4; q.append(np.frombuffer(g,'<f4',m*5,o).reshape(-1,5).astype(float)); o+=20*m
        C.append((nm,q))
    o+=4
    for nm,q in C: H.append(g[o:o+len(q)]); o+=len(q)
    return C,H
def ends(C,wall):
    """[(块, 段, 端, 类型)]：没有另一段墙接着的墙端。类型 0 接着原护栏，1 尽头"""
    K=[(i,j,e) for i,(_,q) in enumerate(C) for j in range(len(q)) for e in (0,1)]; E=np.array([C[i][1][j][-e][[0,1,4]] for i,j,e in K]); t=cKDTree(E); R=[]
    for a,(i,j,e) in enumerate(K):
        if wall[i]:
            n=[K[b] for b in t.query_ball_point(E[a],12) if K[b][:2]!=(i,j)]
            if not any(wall[x[0]] for x in n): R.append((i,j,e,0 if n else 1))
    return R
if __name__=="__main__":
    D=sys.argv[1].rstrip('/')+'/'; C,H=load(D); st=dict(l.split() for l in open(D+'city_static.txt') if l.strip()); wall=[bool(q) and all(h) and st.get(nm)=='0' for (nm,q),h in zip(C,H)]
    rng=np.random.default_rng(5); out=[]; N=int(sys.argv[3]) if len(sys.argv)>3 else 90; A=[s for _,q in C for s in q]; P=np.array([(s[0]+s[-1])/2 for s in A]); T=cKDTree(P[:,[0,1,4]])
    for typ in (0,1):
        R=[r for r in ends(C,wall) if r[3]==typ]; rng.shuffle(R)
        for i,j,e,_ in R[:N]:
            s=C[i][1][j]; p=s[-e]; n=p[2:4]/np.hypot(*p[2:4]); 
            for sg in ((1,-1) if typ==0 else ((-1 if e==0 else 1),)):   # 尽头只从墙这一侧滑出去
                d=(s[-1]-s[0])[:2]; d=d/np.hypot(*d)*sg; L=26.; a=np.radians(10); q=p[:2]-d*L*100-n*(np.tan(a)*(L-3.5)*100+95)
                k=T.query([*(p[:2]-d*L*100),p[4]],k=3)[1]; near=min(np.hypot(*(P[x][:2]-(p[:2]-d*L*100))) for x in k)
                if near>260: continue                                      # 起步处旁边得有同一条护栏，保证是直路段
                z=P[k[0]][4]; h=np.degrees(np.arctan2(*(d*np.cos(a)+n*np.sin(a))[::-1])); out.append((*q,z,h,typ))
    mid=[(i,j) for i,(_,q) in enumerate(C) for j in range(len(q))]; rng.shuffle(mid)   # 对照：直路上护栏中段，类型 2 连续墙、3 原护栏网格（硬段）
    for typ in (2,3):
        c=0
        for i,j in mid:
            if c>=N//2: break
            if wall[i]!=(typ==2) or not H[i][j]: continue
            s=C[i][1][j]; p=s[0]; n=p[2:4]/np.hypot(*p[2:4]); d=(s[-1]-s[0])[:2]; d=d/np.hypot(*d); ok=True
            for u in range(-26,30,4):
                x=p[:2]+d*u*100; k=T.query([*x,p[4]+0*u],k=4)[1]; near=[A[b] for b in k]; ok&=any(abs((v[0][:2]-x)@n)<25 and np.hypot(*(P[b][:2]-x))<220 for v,b in zip(near,k))
            if not ok: continue
            a=np.radians(10); L=26.; q=p[:2]-d*L*100-n*(np.tan(a)*(L-3.5)*100+95); z=P[T.query([*(p[:2]-d*L*100),p[4]])[1]][4]; out.append((*q,z,np.degrees(np.arctan2(*(d*np.cos(a)+n*np.sin(a))[::-1])),typ)); c+=1
    open(sys.argv[2],'w').write('\n'.join('%.0f %.0f %.0f %.1f %d'%x for x in out)); print([sum(x[4]==t for x in out) for t in range(4)],'例：接缝 尽头 墙中段 网格中段')
