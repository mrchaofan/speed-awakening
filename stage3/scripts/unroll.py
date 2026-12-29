"""把前/后灯所在车角沿 u=|y|+(L-x)（后：|y|+x）展开成平面图，用来量灯具轮廓。unroll.py id → /tmp/un_{id}_{F,R}.png"""
import sys; sys.path.insert(0,"stage3/scripts"); import build_car as B; from build_car import *; from PIL import ImageDraw
S=700; import os; LO=os.environ.get("LO"); U0,U1,Z0,Z1=(.15,1.40,.10,.90) if LO else (.15,1.40,.35,1.15)
for k in sys.argv[1:]:
    c=Car(k); B.clip.f=c.f; A=Atlas(c); A.ball=None; hd=np.asarray(Image.open(f"stage3/atlas/{k}_hd.png").convert("RGB")); L,W,H=c.L,c.W,c.H; V,Q=nets(c.f,(-.06,-W/2-.06,.08),(L+.06,.02,1.25),.02); F=np.vstack([Q[:,[0,1,2]],Q[:,[0,2,3]]]); V=V*[1,-1,1]
    g=grad(c.f,V*[1,1,1])[1]; g/=np.maximum(np.linalg.norm(g,axis=1),1e-9)[:,None]
    for t,fr in(("F",1),("R",0)):
        cx=V[F].mean(1); m=(cx[:,0]>L-1.2) if fr else (cx[:,0]<1.2); f=F[m]; r=np.random.default_rng(0); f=np.repeat(f,140,0); a=r.random((len(f),2)); a=np.where(a.sum(1,keepdims=True)>1,1-a,a); w=np.c_[1-a.sum(1),a]
        p=(V[f]*w[...,None]).sum(1); n=(g[f]*w[...,None]).sum(1); ax,ay,az=np.abs(n[:,0]),np.abs(n[:,1])*1.12,n[:,2]; v=np.argmax(np.stack([ay,az,np.where(n[:,0]>0,ax,-1),np.where(n[:,0]<=0,ax,-1)],1),1); v[n[:,2]<-.6]=0
        X,Y=A.px(v,p); C=hd[np.clip(Y.astype(int),0,AH-1),np.clip(X.astype(int),0,AW-1)]; u=np.abs(p[:,1])+((L-p[:,0]) if fr else p[:,0]); w_,h_=int((U1-U0)*S),int((Z1-Z0)*S); i=((u-U0)*S).astype(int); j=((Z1-p[:,2])*S).astype(int); ok=(i>=0)&(i<w_)&(j>=0)&(j<h_); im=np.zeros((h_,w_,3),np.uint8); vv=np.zeros((h_,w_),int)-1; o=np.argsort(n[ok,2]); im[j[ok][o],i[ok][o]]=C[ok][o]; vv[j[ok][o],i[ok][o]]=v[ok][o]
        q=nd.distance_transform_edt(vv<0,return_distances=False,return_indices=True); im=im[q[0],q[1]]; vv=nd.median_filter(vv[q[0],q[1]],5); e=(vv!=np.roll(vv,1,0))|(vv!=np.roll(vv,1,1)); im[e]=(0,255,255)
        I=Image.fromarray(im); d=ImageDraw.Draw(I)
        for x in np.arange(.2,1.4,.1): d.line([((x-U0)*S,0),((x-U0)*S,h_)],fill=(0,160,0)); d.text(((x-U0)*S+2,2),f"{x:.1f}",fill=(0,255,0))
        for z in np.arange(.2,1.15,.1): d.line([(0,(Z1-z)*S),(w_,(Z1-z)*S)],fill=(0,160,0)); d.text((2,(Z1-z)*S+1),f"{z:.1f}",fill=(0,255,0))
        d.text((60,20),k+t,fill=(255,0,255)); I.save(f"/tmp/un_{k}_{t}{'L' if LO else ''}.png")
