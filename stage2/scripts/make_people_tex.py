"""真人四视图 out_*.png → 图集 T_people_D（8192×4096，5×4 格，每格 1536×1024）。逐视图按人体模型轮廓配准：先对齐外框，再逐行拉伸到同宽；轮廓外用最近的人物颜色填满，投影时不漏背景。"""
import numpy as np, scipy.ndimage as nd, sys; from PIL import Image; from multiprocessing import Pool
sys.path.insert(0,"stage2/scripts"); from people_sheets import NAMES
P="stage2/people/"; L=lambda f:np.asarray(Image.open(f).convert("RGB")).astype(float)
def mask(a,ref,th):
    m=np.abs(a-ref).max(2)>th; m=nd.binary_opening(nd.binary_fill_holes(m),iterations=1); l,n=nd.label(m); s=nd.sum(m,l,range(1,n+1)); return np.isin(l,[i+1 for i in range(n) if s[i]>.02*s.max()])
def ext(m):
    """逐行左右边界，空行沿用邻行"""
    ys=np.nonzero(m.any(1))[0]; lo=np.array([np.argmax(m[y]) for y in ys]); hi=np.array([m.shape[1]-1-np.argmax(m[y][::-1]) for y in ys]); q=np.arange(m.shape[0]); return np.interp(q,ys,lo),np.interp(q,ys,hi),ys[0],ys[-1]
def one(n):
    A,B=L(P+f"in_{n}.png"),np.asarray(Image.open(P+f"out_{n}.png").convert("RGB").resize((1536,1024),Image.LANCZOS)).astype(float); O=np.zeros((1024,1536,3)); iou=[]
    for k in range(4):
        a,b=A[:,k*384:k*384+384],B[:,k*384:k*384+384]; bg=np.median(np.vstack([b[:4].reshape(-1,3),b[:,:3].reshape(-1,3)]),0); ma,mb=mask(a,np.array([204.]*3),2),mask(b,bg,11)
        la,ha,ya0,ya1=ext(ma); lb,hb,yb0,yb1=ext(mb); y=np.arange(1024); ys=np.clip(yb0+(y-ya0)*(yb1-yb0)/(ya1-ya0),0,1023); lb,hb=np.interp(ys,y,lb),np.interp(ys,y,hb)
        wa,wb=np.maximum(ha-la,4),np.maximum(hb-lb,4); sc=np.clip(wb/wa,.8,1.25); ca,cb=(la+ha)/2,(lb+hb)/2; sf=lambda v:nd.gaussian_filter1d(v,5); sc,of=sf(sc),sf(np.clip(cb-ca,-14,14))
        X=np.arange(384)[None]; xs=ca[:,None]+(X-ca[:,None])*sc[:,None]+of[:,None]; co=np.array([np.repeat(ys[:,None],384,1),xs]); er=nd.binary_erosion(mb,iterations=2); ix=nd.distance_transform_edt(~er,return_distances=False,return_indices=True); f=b[ix[0],ix[1]]
        O[:,k*384:k*384+384]=np.dstack([nd.map_coordinates(f[...,c],co,order=1,mode="nearest") for c in range(3)]); mw=nd.map_coordinates(mb.astype(float),co,order=1)>.5; iou.append((mw&ma).sum()/(mw|ma).sum())
    return n,O,iou
if __name__=="__main__":
    T=np.zeros((4096,8192,3),np.uint8)
    with Pool(6) as p:
        for n,O,iou in p.imap(one,NAMES): i=NAMES.index(n); T[i//5*1024:i//5*1024+1024,i%5*1536:i%5*1536+1536]=np.clip(O,0,255); print(n,"轮廓重合",np.round(iou,2))
    Image.fromarray(T).save("stage2/tex/T_people_D.png")
