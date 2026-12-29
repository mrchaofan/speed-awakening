"""行人四视图：把 people.py 的人体渲染成 前/左/后/右 四视图（1536×1024）→ stage2/people/in_*.png，供生图模型改画成真人；坐标变换存 view.json。
bake(name,G) 供 parts.py 调用：按可见性把每个三角形分到最正对的一面，写图集 UV。"""
import numpy as np, json, os
np.seterr(all='ignore'); W4,HV=384,1024; DIRS=[(1,0),(0,1),(-1,0),(0,-1)]                             # 观察方向（人→相机）
NAMES=[f"H_walk{i}" for i in range(8)]+[f"H_stand{i}" for i in range(6)]+[f"H_sit{i}" for i in range(4)]
def sheet_hash():
    import hashlib; return hashlib.md5(open("stage2/scripts/people.py","rb").read()+open("stage2/scripts/people_sheets.py","rb").read()).hexdigest()
def merge(g):
    V=[];N=[];C=[];U=[];F=[];o=0
    for v,n,u,c,f in g.d["Human"]: V.append(v);N.append(n);C.append(c);U.append(u);F.append(f+o);o+=len(v)
    return np.vstack(V),np.vstack(N),np.vstack(C),np.vstack(U),np.vstack(F)
def project(V):
    """每视图 (px,py,depth)，统一比例，脚底对齐"""
    lo,hi=V.min(0),V.max(0); w=max(hi[0]-lo[0],hi[1]-lo[1]); s=min(984/(hi[2]-lo[2]),366/w); c=(lo+hi)/2; R=[]
    for k,(dx,dy) in enumerate(DIRS): r=np.array([-dy,dx]); h=(V[:,:2]-c[:2])@r; R.append(np.c_[k*W4+W4/2+h*s,1004-(V[:,2]-lo[2])*s,(V[:,:2]-c[:2])@np.array([dx,dy])*s])
    return R
def raster(P,F,k,val=None):
    """单视图 z 缓冲；val 为逐顶点颜色时同时出图"""
    Z=np.full((HV,W4),-1e9); I=np.full((HV,W4),-1); X=np.zeros((HV,W4,3)) if val is not None else None; Q=P-[k*W4,0,0]; T=Q[F]; A=(T[:,1,0]-T[:,0,0])*(T[:,2,1]-T[:,0,1])-(T[:,1,1]-T[:,0,1])*(T[:,2,0]-T[:,0,0])
    x0=np.clip(np.floor(T[...,0].min(1)),0,W4-1).astype(int); x1=np.clip(np.ceil(T[...,0].max(1)),0,W4-1).astype(int); y0=np.clip(np.floor(T[...,1].min(1)),0,HV-1).astype(int); y1=np.clip(np.ceil(T[...,1].max(1)),0,HV-1).astype(int)
    for i in np.nonzero(abs(A)>1e-6)[0]:
        a,b,c=T[i]; yy,xx=np.mgrid[y0[i]:y1[i]+1,x0[i]:x1[i]+1]; px,py=xx+.5,yy+.5; w1=((px-a[0])*(c[1]-a[1])-(py-a[1])*(c[0]-a[0]))/A[i]; w2=((b[0]-a[0])*(py-a[1])-(b[1]-a[1])*(px-a[0]))/A[i]; w0=1-w1-w2; m=(w0>=-.01)&(w1>=-.01)&(w2>=-.01); z=w0*a[2]+w1*b[2]+w2*c[2]; sl=(slice(y0[i],y1[i]+1),slice(x0[i],x1[i]+1)); m&=z>Z[sl]
        if m.any():
            Z[sl][m]=z[m]; I[sl][m]=i
            if X is not None: q=val[F[i]]; X[sl][m]=(w0[...,None]*q[0]+w1[...,None]*q[1]+w2[...,None]*q[2])[m]
    return Z,I,X
def bake(name,g):
    """返回新 Human 块：顶点色 r=摆动(.5 为静止) g=到关节距离 b=上衣可染色 a=粗糙度提示；uv=图集坐标"""
    from scipy.spatial import cKDTree
    V,N,C,U,F=merge(g); P=project(V); n=N[F].mean(1); cen=V[F].mean(1); sc=[]; vs=[]; ca=C[F,3].mean(1); zt=V[:,2].max(); hd=np.clip((cen[:,2]-(zt-.27*(zt-V[:,2].min() if zt>1.45 else 1.7)*.62))/.02,0,1)       # 头部：正脸与后脑尽量各用一张，接缝推到耳后
    lab,ew=None,np.sort(np.vstack([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]),1)
    for k,(dx,dy) in enumerate(DIRS):
        Z,I,_=raster(P[k],F,k); q=P[k][F].mean(1); x=np.clip((q[:,0]-k*W4).astype(int),1,W4-2); y=np.clip(q[:,1].astype(int),1,HV-2); vis=np.max([Z[y+a,x+b] for a in(-1,0,1) for b in(-1,0,1)],0)<=q[:,2]+7; f=n[:,0]*dx+n[:,1]*dy; vs.append(vis&(f>.02)); sc.append(f+(0 if k%2 else .18+hd*(.42 if k==0 else .22))-np.where(vis,0,1.2))
    S=np.array(sc); vs=np.array(vs); _,ei=np.unique(ew,axis=0,return_inverse=True); T_=np.tile(np.arange(len(F)),3); from scipy.sparse import coo_matrix
    ei=np.asarray(ei).ravel(); M=coo_matrix((np.ones(len(T_)),(T_,ei)),(len(F),ei.max()+1)).tocsr(); K=M@M.T; dg=np.asarray(K.sum(1)).ravel()
    for _ in range(12): S=.5*S+.5*(K@S.T/dg[:,None]).T                                                                             # 沿网格平滑打分，接缝不再锯齿
    v=np.argmax(np.where(vs,S,S-.8),0); ok=vs[v,np.arange(len(F))]; i=NAMES.index(name); ox,oy=i%5*1536,i//5*1024; Pa=np.stack(P); Pv=Pa[v[:,None],F].copy(); Pv[...,1]+=(np.clip(n[:,2]-.35,0,1)*hd*46)[:,None]                    # 头顶往下取发色，避开轮廓边
    cm=np.array([1,-1,1.]); Pm=np.stack(project(V*cm))                                                                              # 被手挡住的面：改用身体另一侧的对称位置
    # project 按外框居中，镜像后的外框中心也镜像，需换回原中心
    cy=(V[:,1].min()+V[:,1].max()); sc_=min(984/(V[:,2].max()-V[:,2].min()),366/max(np.ptp(V[:,0]),np.ptp(V[:,1]))); Pm=np.stack([Pm[k]+[(-cy)*DIRS[k][0]*sc_*1.,0,0] for k in range(4)])
    for cl in(0,1):
        w=(ca<.62)==bool(cl); a,b=np.nonzero(w&~ok)[0],np.nonzero(w&ok)[0]
        if len(a) and len(b): d,j=cKDTree(cen[b]).query(cen[a]*cm); h=d<.03; Pv[a[h]]=Pm[v[b[j[h]]][:,None],F[a[h]]]; ok[a[h]]=True
    uv=np.stack([(Pv[...,0]+ox)/8192,(Pv[...,1]+oy)/4096],-1).reshape(-1,2)
    for cl in(0,1):                                                                                                                    # 四面都看不见的面：取最近可见同类面的颜色
        w=(ca<.62)==bool(cl); a,b=np.nonzero(w&~ok)[0],np.nonzero(w&ok)[0]
        if len(a) and len(b): j=b[cKDTree(cen[b]).query(cen[a])[1]]; q=uv.reshape(-1,3,2); q[a]=q[j].mean(1)[:,None]; uv=q.reshape(-1,2)
    f=F.ravel(); c=np.c_[np.clip(U[f,0]*.5+.5,0,1),np.clip(U[f,1],0,1),(C[f,3]>.99)*1.,np.clip(C[f,3],0,.9)]; return [(V[f],N[f],uv,c,np.arange(len(f)).reshape(-1,3))]
TOP={"H_walk0":(.13,.22,.36),"H_walk1":(.62,.50,.36),"H_walk2":(.55,.58,.60),"H_walk3":(.75,.42,.40),"H_walk4":(.30,.34,.32),"H_walk5":(.55,.20,.22),"H_walk6":(.80,.55,.12),"H_walk7":(.18,.19,.20),"H_stand0":(.70,.70,.68),"H_stand1":(.35,.45,.60),"H_stand2":(.10,.11,.12),"H_stand3":(.48,.30,.38),"H_stand4":(.22,.26,.36),"H_stand5":(.25,.42,.36),"H_sit0":(.20,.38,.30),"H_sit1":(.66,.60,.50),"H_sit2":(.60,.62,.62),"H_sit3":(.70,.30,.18)}
DESC={"H_walk0":"young man student, navy zip jacket, dark blue jeans, white sneakers, dark blue backpack","H_walk1":"young woman, camel wool coat, black trousers, black shoes, long brown hair, red tote bag","H_walk2":"elderly man with grey hair, light grey-blue shirt, khaki trousers, black cloth shoes","H_walk3":"young woman, dusty pink cotton t-shirt, blue jeans, white sneakers, ponytail","H_walk4":"weathered 60 year old porter, faded green work shirt, black trousers, dark blue cap","H_walk5":"woman, dark red knee-length cotton dress with small flowers, black bob hair","H_walk6":"10 year old schoolboy, yellow jacket, blue trousers, white sneakers, red school backpack","H_walk7":"man, black t-shirt with faded print, khaki trousers, white sneakers, plastic shopping bags","H_stand0":"shop cook, white t-shirt, dark red apron, black trousers","H_stand1":"young woman, denim jacket, dark trousers, white sneakers, bob hair, holding a phone","H_stand2":"young man, black zip hoodie, blue jeans, backpack, holding a phone","H_stand3":"elderly woman, purple patterned blouse, brown trousers, grey hair in a bun","H_stand4":"elderly man, dark blue jacket, black trousers, dark cap","H_stand5":"woman, dark green linen dress, long brown hair","H_sit0":"man sitting, dark green t-shirt, dark jeans","H_sit1":"young woman sitting, beige jacket, black trousers, ponytail","H_sit2":"elderly man sitting, grey checked shirt, khaki trousers, grey hair","H_sit3":"woman sitting, rust-orange t-shirt, blue jeans, bob hair"}
def sheet(a):
    name,(V,N,C,U,F)=a; from PIL import Image
    P=project(V); im=np.full((HV,W4*4,3),.80); col=C[:,:3]**(1/2.2); t=C[:,3]>.99; col[t]=(np.array(TOP[name])**(1/1.6))*np.clip(C[t,:3],.3,1.1)
    for k,(dx,dy) in enumerate(DIRS): L=.62+.38*np.clip(N@np.array([dx*.8,dy*.8,.55]),0,1); Z,I,X=raster(P[k],F,k,np.clip(col*L[:,None],0,1)); m=I>=0; im[:,k*W4:(k+1)*W4][m]=X[m]
    Image.fromarray((im*255).astype("u1")).save(f"stage2/people/in_{name}.png")
    open(f"stage2/people/{name}.txt","w").write(f"This is a 3D game character turnaround sheet with four orthographic views side by side: front, left side, back, right side. Repaint it as real photographs of the same real Chinese person: {DESC[name]}. Keep EXACTLY the same silhouettes, poses, body proportions, positions and sizes of all four views, pixel aligned with the input. Realistic natural face with real eyes, real skin texture, real hair strands, realistic everyday clothes with seams, folds, buttons, pockets, wear and fabric texture. All four views show the same person and the same clothes. Flat even diffuse studio light, no cast shadows on background, plain uniform light grey background. No text, no logos.")
def _bk(a): g=type("g",(),{})(); V,N,C,U,F=a[1]; g.d={"Human":[(V,N,U,C,F)]}; return a[0],bake(a[0],g)
if __name__=="__main__":
    import sys; sys.path.insert(0,"stage2/scripts"); os.environ["SA_RAW_PEOPLE"]="1"; from multiprocessing import Pool; from parts import PARTS; os.makedirs("stage2/people",exist_ok=True)
    with Pool(6) as p:
        if sys.argv[1:]==["bake"]: import pickle; pickle.dump({"h":sheet_hash(),**dict(p.map(_bk,[(n,merge(PARTS[n])) for n in NAMES]))},open("stage2/people/baked.pkl","wb"))
        else: p.map(sheet,[(n,merge(PARTS[n])) for n in NAMES])
