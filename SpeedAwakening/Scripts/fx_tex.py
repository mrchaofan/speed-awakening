"""生成胎烟与胎印贴图（用项目 .venv 运行，输出 Scripts/fx/*.png，再由 make_fx.py 导入）。
T_FxSmoke：8 种烟团，4×2 图集，由三维密度场积分得到：RG 平均法线、B 顶光自遮挡、A 光学厚度。
T_FxTread：胎印。U 沿行驶方向 2 m 平铺，V 横跨胎宽。R 拖擦条纹、G 花纹块、B 磨损噪声。"""
import numpy as np, os
from scipy import ndimage as nd
from PIL import Image
O=os.path.join(os.path.dirname(os.path.abspath(__file__)),"fx"); os.makedirs(O,exist_ok=True); R=np.random.default_rng(75)
def fbm(n,base,octs,gain=.55):
    s=0; a=1.; k=base
    for _ in range(octs): s=s+a*nd.zoom(R.random((k,)*3),n/k,order=3,mode="grid-wrap",grid_mode=True); a*=gain; k*=2
    return (s-s.mean())/s.std()
N=128; ax=(np.arange(N)+.5)/N*2-1; X,Y,Z=np.meshgrid(ax,ax,ax,indexing="ij")   # X 右 Y 下 Z 进深
at=np.zeros((512,1024,4))
for v in range(8):
    f=fbm(N,4,5); w=[fbm(N,4,2)*.10 for _ in range(3)]; r=np.sqrt((X+w[0])**2+(Y+w[1])**2+(Z+w[2])**2)
    d=np.clip((.70-r)*2.4+f*.20,0,1)*np.clip((.98-np.sqrt(X**2+Y**2+Z**2))*5,0,1); d=d**1.2
    k=7./N; W=d*np.exp(-np.cumsum(d,2)*k); sw=W.sum(2)+1e-6; ds=nd.gaussian_filter(d,3.5); G=[-g for g in np.gradient(ds)]; L=np.sqrt(sum(g*g for g in G))+1e-4; n=[(W*g/L).sum(2)/sw for g in G]
    top=np.exp(-np.cumsum(nd.gaussian_filter(d,1.5),1)*k*.75); B=(W*top).sum(2)/sw; A=d.sum(2)*2/N
    im=np.stack([n[0]*.5+.5,n[1]*.5+.5,B,A/1.5],-1).transpose(1,0,2); m=im[...,3]>.004; i=nd.distance_transform_edt(~m,return_distances=False,return_indices=True)
    for c in range(3): im[...,c]=im[...,c][tuple(i)]   # 边缘外补色，避免缩小贴图时渗出黑边
    y,x=divmod(v,4); at[y*256:y*256+256,x*256:x*256+256]=np.clip(nd.zoom(im,(2,2,1),order=1),0,1)
Image.fromarray((at*255+.5).astype(np.uint8),"RGBA").save(O+"/T_FxSmoke.png")
H,Wd=256,1024
def tile(sy,sx): g=nd.gaussian_filter(R.standard_normal((H,Wd)),(sy,sx),mode="wrap"); return g/g.std()
st=np.clip(.5+.23*(.55*tile(1,90)+.35*tile(3.5,160)+.35*tile(.6,14)+.25*tile(.8,.9)),0,1)
v=(np.arange(H)+.5)/H; g=np.ones((H,Wd)); u=(np.arange(Wd)+.5)/Wd*2.0
for c in(.20,.40,.60,.80): g*=np.clip(np.abs(v-c)/.010-.55,0,1)[:,None]*.85+.15   # 四条纵沟
for lo,hi,sl in((.0,.20,.5),(.80,1.,-.5)):   # 肩部横沟，节距 28.6 mm
    q=((u[None,:]+(v[:,None]-lo)*sl*.2)*35)%1; b=((v>=lo)&(v<=hi))[:,None]; g*=np.where(b,.35+.65*np.clip(np.abs(q-.5)*14-1.2,0,1),1)
g=nd.gaussian_filter(g,.6,mode="wrap"); ed=np.clip(.5+.22*(.8*tile(5,12)+.5*tile(2,4)+.5*tile(18,60)),0,1)
Image.fromarray((np.stack([st,g,ed],-1)*255+.5).astype(np.uint8)).save(O+"/T_FxTread.png"); print("ok")
