"""灰盒生成：旗舰路线路面/护栏/挡墙/桥墩、地形、江面、体块建筑、轻轨 → 二进制网格。
内部坐标：x 东、y 北、z 上（米，江面=0）；输出 UE：X=x*100, Y=-y*100, Z=z*100（厘米，左手系）。"""
import sys,struct,json; sys.path.insert(0,"stage0/scripts")
from network import *
from check import curv,sim
from scipy.ndimage import gaussian_filter,percentile_filter
from scipy.spatial import cKDTree
from shapely.geometry import Polygon
OUT="SpeedAwakening/Content/Data/"
r=ROUTES["1 李子坝全环"]; P=r["xy"]; N=len(P); ds=r["L"]/N
Z=gaussian_filter1d(r["z"],5,mode="wrap")
W=gaussian_filter1d(np.maximum(r["w"],9.0),5,mode="wrap")         # 弯道处留足宽度
K=gaussian_filter1d(curv(r),2,mode="wrap"); W=W+np.clip(1.6-abs(1/np.where(abs(K)<1e-4,1e-4,K))/25,0,1.6)   # 急弯加宽
T=np.roll(P,-1,0)-np.roll(P,1,0); T/=np.hypot(*T.T)[:,None]; Nl=np.c_[-T[:,1],T[:,0]]   # 左法线
bank=gaussian_filter1d(np.clip(K*28*28/9.81*.35,-.05,.05),6,mode="wrap")               # 向弯内倾斜，最大 5%
EL=P+Nl*(W/2)[:,None]; ER=P-Nl*(W/2)[:,None]; ZL=Z-bank*W/2; ZR=Z+bank*W/2
# --- 自检：竖曲线与路段互相侵入 ---
zpp=(np.roll(Z,-1)-2*Z+np.roll(Z,1))/ds**2; v120=33.33
print("坡顶最小竖曲线半径 %.0fm（120km/h 不腾空需 ≥113m）"%(1/max(-zpp.min(),1e-9)),"谷底 %.0fm"%(1/zpp.max()),"最大坡度 %.1f%%"%(abs(np.gradient(Z,ds)).max()*100),"宽 %.1f~%.1f"%(W.min(),W.max()))
tr=cKDTree(P); bad=set()
for i,j in tr.query_pairs(16):
    g=min(abs(i-j),N-abs(i-j))*ds
    if g>70 and np.hypot(*(P[i]-P[j]))<(W[i]+W[j])/2+1.5 and abs(Z[i]-Z[j])<5.5: bad.add((i//10*10,j//10*10))
print("路段互相侵入:",sorted(bad)[:20])
sec=[]
def mesh(name,mat,V,F,want=None,col=1,smooth=True):
    """want: 每个三角形期望法线方向(函数或向量)；统一 UE 正面为 cross(v2-v0,v1-v0)（UE 坐标）。"""
    V=np.asarray(V,float); F=np.asarray(F,int); U=V*[100,-100,100]
    n=np.cross(U[F[:,2]]-U[F[:,0]],U[F[:,1]]-U[F[:,0]]); 
    if want is not None:
        w=np.asarray(want,float)*[1,-1,1]; w=np.broadcast_to(w,n.shape); f=(n*w).sum(1)<0; F=F.copy(); F[f]=F[f][:,[0,2,1]]; n[f]*=-1
    vn=np.zeros_like(U)
    for k in range(3): np.add.at(vn,F[:,k],n)
    vn/=np.maximum(np.linalg.norm(vn,axis=1),1e-9)[:,None]; sec.append((name,mat,col,U.astype("<f4"),vn.astype("<f4"),F.astype("<i4")))
def strip(A,B,za,zb,closed=True):
    n=len(A); V=np.vstack([np.c_[A,za],np.c_[B,zb]]); i=np.arange(n if closed else n-1); j=(i+1)%n
    return V,np.vstack([np.c_[i,j,n+i],np.c_[j,n+j,n+i]])
def up(F): return np.tile([0,0,1.],(len(F),1))
def side(F,d,n): e=np.arange(n); return np.vstack([np.c_[d,np.zeros(n)]]*2)
V,F=strip(EL,ER,ZL,ZR); mesh("road",0,V,F,up(F))
for s,E,Ze in((1,EL,ZL),(-1,ER,ZR)):
    D=Nl*s; lw=.18; I=E-D*.35; O=I+D*.12
    V,F=strip(I,I-0*D+D*.12,Ze+.02,Ze+.02); V,F=strip(E-D*.75,E-D*.6,Ze+.015,Ze+.015); mesh("edge",1,V,F,up(F),0)      # 边线
    A=E+D*.0; B=E+D*.35                                                      # 护栏：连续平滑内侧面
    V,F=strip(A,A,Ze-.1,Ze+1.0); mesh("rail_in",2,V,F,side(F,-D,N)); V,F=strip(A,B,Ze+1.,Ze+1.); mesh("rail_top",2,V,F,up(F),0); V,F=strip(B,B,Ze-1.2,Ze+1.); mesh("rail_out",2,V,F,side(F,D,N),0)
V,F=strip(EL+Nl*.35,ER-Nl*.35,ZL-1.2,ZR-1.2); mesh("deck",3,V,F,-up(F),0)
# 中心虚线：3m 线 6m 空
c=np.arange(0,N-1); c=c[(c%3)==0]; V=np.vstack([np.r_[P[i]+Nl[i]*a,Z[i]+.02][None] for i in c for a in(.07,-.07)]+[np.r_[P[(i+1)%N]+Nl[(i+1)%N]*a,Z[(i+1)%N]+.02][None] for i in c for a in(.07,-.07)])
m=len(c)*2; k=np.arange(len(c))*2; F=np.vstack([np.c_[k,k+1,m+k],np.c_[k+1,m+k+1,m+k]]); mesh("dash",1,V,F,up(F),0)
# --- 地形 ---
g=8.; gx=np.arange(-1700,901,g); gy=np.arange(-800,1701,g); X,Y=np.meshgrid(gx,gy); Q=np.c_[X.ravel(),Y.ravel()]
H=terrain(Q).reshape(X.shape); H=gaussian_filter(percentile_filter(H,25,size=5),1.2)
from shapely import distance,points
river=(is_north(Q)&(distance(points(Q),SHORE)<CHANNEL)).reshape(X.shape); H[river]=-6; H[H<1.5]=-6   # 近岸 DEM 在 0m 上下抖动会与江面闪烁，统一压成河床
dn=tr.query_ball_point(Q,24); H=H.ravel()
for q,ids in enumerate(dn):
    if not ids: continue
    ids=np.array(ids); d=np.hypot(*(P[ids]-Q[q]).T); hw=W[ids]/2; near=d<hw+12
    if near.any():
        lo=(Z[ids]-abs(bank[ids])*hw-.55)[near].min()
        k=ids[near][np.argmin(d[near])]
        if H[q]>lo: H[q]=lo                                                  # 切坡
        elif lo-H[q]<7 and Z[ids][near].max()-Z[ids][near].min()<6: H[q]=lo  # 填方路基
    else:
        k=ids[np.argmin(d)]; t=np.clip((d.min()-hw[np.argmin(d)]-12)/8,0,1); lo=Z[ids].min()-.55
        if H[q]>lo+14*t+4: H[q]=lo+14*t+4                                    # 挡墙顶渐变
H=H.reshape(X.shape); ny,nx_=X.shape; i,j=np.meshgrid(np.arange(ny-1),np.arange(nx_-1),indexing="ij"); a=(i*nx_+j).ravel()
F=np.vstack([np.c_[a,a+1,a+nx_],np.c_[a+1,a+nx_+1,a+nx_]]); mesh("terrain",4,np.c_[Q,H.ravel()],F,up(F))
from scipy.interpolate import RegularGridInterpolator
hz=RegularGridInterpolator((gy,gx),H,bounds_error=False,fill_value=0.); hat=lambda p:hz(np.atleast_2d(p)[:,::-1])
over=Z-abs(bank)*W/2-hat(P); print("路面低于地形的采样点:",int((over<.2).sum()),"/",N,"桥梁段占比 %.0f%%"%((over>7).mean()*100))
for s,E,Ze in((1,EL,ZL),(-1,ER,ZR)):                                         # 路基侧墙：离地 <7m 时落到地面
    D=Nl*s; b=E+D*.35; gnd=hat(b+D*1.5); h=Ze-gnd; bot=np.where(h<7,np.minimum(gnd-1.5,Ze-1.2),Ze-1.2); V,F=strip(b,b,Ze-1.15,bot); mesh("skirt",3,V,F,side(F,D,N),0)
mesh("water",5,[[-4000,-4000,0],[4000,-4000,0],[4000,4000,0],[-4000,4000,0]],[[0,1,2],[0,2,3]],[0,0,1],0)
# --- 盒子（实例化）：中心, 半尺寸, 朝向, 类别 ---
box=[]
def add_box(c,half,yaw,kind): box.append((*c,*half,yaw,kind))
step=int(28/ds)
for i in range(0,N,step):
    if over[i]>7:
        d=np.hypot(*(P-P[i]).T); low=(d<W/2+2.6)&(Z<Z[i]-5)
        if low.any(): continue
        g0=hat(P[i])[0]; hh=(Z[i]-1.1-g0+8)/2; add_box((*P[i],Z[i]-1.1-hh),(1.1,1.6,hh),np.arctan2(*T[i][::-1]),1)
B=json.load(open("stage1/data/osm_buildings.json"))["elements"]; nb=0; skip=0; rng=np.random.default_rng(7)
def put(poly,levels,north):
    global nb,skip
    R=poly.minimum_rotated_rectangle
    if R.geom_type!="Polygon" or poly.area<40: return
    q=np.array(R.exterior.coords)[:4]; u=q[1]-q[0]; v=q[2]-q[1]; c=q.mean(0); L1,L2=np.hypot(*u),np.hypot(*v)
    if L1>140 or L2>140 or not(-1690<c[0]<890 and -790<c[1]<1690): return
    base=hat(q).min(); 
    if base<3: return
    raw=float(terrain(c[None])[0]); h=levels*3.2 if levels else float(np.clip(raw-hat(c)[0]+rng.uniform(12,30),9,95)); top=hat(c)[0]+h
    ids=tr.query_ball_point(c,np.hypot(L1,L2)/2+14)
    if ids:
        dd=distance(points(P[ids]),R)
        if ((dd<W[ids]/2+2.5)&(Z[ids]<top+7)).any(): skip+=1; return
    add_box((*c,(top+base-3)/2),(L1/2,L2/2,(top-base+3)/2),np.arctan2(u[1],u[0]),0); nb+=1
for e in B:
    G=np.array([(p["lon"],p["lat"]) for p in e["geometry"]]); far_=G[0,0]>106.56
    if len(G)<4: continue
    q=ctm2l(np.c_[(G[:,0]-CLO)*CKX,(G[:,1]-CLA)*KY]) if far_ else np.array([xy(b,a) for a,b in G])
    if far_ and (~is_north(q)|(distance(points(q),SHORE)<CHANNEL+45)).any(): continue
    try: lv=float(e["tags"].get("building:levels",0))
    except ValueError: lv=0
    put(Polygon(q).buffer(0),lv,far_)
print("体块建筑",nb,"因压占道路跳过",skip)
# 轻轨 2 号线：站内轨面 62m；与嘉陵新路交叉处按 OSM 图层在路面上方
rail=np.vstack([ways[825814197]["p"][::-1] if np.hypot(*ways[825814197]["p"][0])<60 else ways[825814197]["p"], ways[584178334]["p"][::-1],ways[584178337]["p"][::-1]])
rp,rs=resample(rail,8); s0=rs[np.argmin(np.hypot(*rp.T))]; sx=rs[np.argmin(np.hypot(*(rp-(-455,-309)).T))]
rz=PchipInterpolator([0,s0-620,s0-420,s0-70,s0+70,s0+130,sx-15,sx+15,rs[-1]],[56,57,58.4,62,62,64.6,91,92,118])(rs); td=np.gradient(rp,axis=0); td/=np.hypot(*td.T)[:,None]; ln=np.c_[-td[:,1],td[:,0]]
for o in(0,):
    a,b=rp+ln*2.6,rp-ln*2.6; V,F=strip(a,b,rz,rz,False); mesh("beam",3,V,F,up(F),0); V,F=strip(a,b,rz-1.6,rz-1.6,False); mesh("beam",3,V,F,-up(F),0)
    for s,E in((1,a),(-1,b)): V,F=strip(E,E,rz-1.6,rz,False); mesh("beam",3,V,F,np.vstack([np.c_[(ln*s)[:-1],np.zeros(len(E)-1)]]*2),0)
for k in range(0,len(rp),4):
    g0=hat(rp[k])[0]; ids=tr.query_ball_point(rp[k],9)
    if abs(rs[k]-s0)<60 or rz[k]-g0<5 or any(Z[q]<rz[k] for q in ids): continue
    hh=(rz[k]-1.6-g0+6)/2; add_box((*rp[k],rz[k]-1.6-hh),(.9,.9,hh),0,1)
k0=np.argmin(np.hypot(*rp.T)); yaw=np.arctan2(*td[k0][::-1]); g0=hat((0,0))[0]; dr=tr.query((0,0)); print("穿楼建筑中心距旗舰路面中线 %.0fm，路面高 %.0f，地面 %.0f"%(dr[0],Z[dr[1]],g0))
hw=min(14.,dr[0]-W[dr[1]]/2-3); cc=rp[k0]
add_box((*cc,(g0-4+57)/2),(33,hw,(57-g0+4)/2),yaw,2); add_box((*cc,(72+112)/2),(33,hw,20),yaw,2)
for s in(1,-1): add_box((*(cc+ln[k0]*s*(hw-1.5)),64.5),(33,1.5,7.5),yaw,2)
print("轻轨在嘉陵新路上方净空 %.1fm"%(np.interp(sx,rs,rz)-1.6-Z[np.argmin(np.hypot(*(P-(-455,-309)).T))]))
with open(OUT+"world.bin","wb") as f:
    f.write(struct.pack("<4sii",b"SAW1",len(sec),len(box)))
    for n,m,cflag,U,vn,F in sec: f.write(struct.pack("<iiii",m,cflag,len(U),len(F))); f.write(U.tobytes()); f.write(vn.tobytes()); f.write(F.tobytes())
    for x,y,zc,a,b,c,yw,k in box: f.write(struct.pack("<8f",x*100,-y*100,zc*100,a,b,c,-math.degrees(yw),k))
v,t=sim(dict(r,z=Z)); 
with open(OUT+"route1.bin","wb") as f:
    f.write(struct.pack("<4si",b"SAR1",N))
    np.c_[P[:,0]*100,-P[:,1]*100,Z*100,W*100,v*100].astype("<f4").tofile(f)
import os; print("三角形",sum(len(s[5]) for s in sec),"盒子",len(box),"文件 %.1fMB"%(os.path.getsize(OUT+"world.bin")/1e6),"理想单圈 %.0fs"%t)
np.savez("stage1/data/flagship.npz",P=P,Z=Z,W=W,v=v)
