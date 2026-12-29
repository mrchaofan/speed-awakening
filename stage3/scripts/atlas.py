"""米制图集 4096x2048：侧(0,0)、俯视左半(0,1000)、前(2760,0)、后(2760,1000)；P px/m。
atlas.py cut id...   由四视图重采样成底图并切 6 块（stage3/tiles/{id}_{块}_i.png）
atlas.py join id... 前缀 输出名  把细化后的块拼回图集"""
import sys; sys.path.insert(0,"stage3/scripts"); from shell import *
P=580.; AW,AH=4096,2048; OX,OZ=30,30
TILES=dict(s0=(0,0),s1=(1300,0),t0=(0,1000),t1=(1300,1000),f=(2660,0),r=(2660,1000)); TW,TH=1536,1024
def region(c):
    """各视图：(图集原点x, 原点y, u 方向, w 方向)；u,w 米"""
    return dict(side=(OX,900,1,-1),top=(OX,1000+920,1,-1),front=(3428,900,-1,-1),rear=(3428,1900,1,-1))
def atlas_uv(v,u,w): x,y,a,b=region(None)[v]; return (x+a*u*P)/AW,(y+b*np.abs(w)*P if v=="top" else y+b*w*P)/AH
def resample(c,im,order=1):
    """把四视图（或分割图、法线图）按各视图米制映射采样成图集"""
    out=np.full((AH,AW)+im.shape[2:],214.); 
    for v,(x0,x1,y0,y1) in dict(side=(0,2760,0,1000),top=(0,2760,1000,2048),front=(2760,4096,0,1000),rear=(2760,4096,1000,2048)).items():
        X,Y=np.meshgrid(np.arange(x0,x1),np.arange(y0,y1)); ox,oy,a,b=region(c)[v]; u=(X-ox)*a/P; w=(Y-oy)*b/P
        U=np.interp(u,[-1,0,*c.wx,c.L,c.L+1],[-1,0,*c.wraw,c.L,c.L+1]) if v in("side","top") else u
        (ou,su),(ow,sw)=getattr(c,"m"+v); px=ou+U*su; py=ow+w*sw
        for ch in range(im.shape[2]): out[y0:y1,x0:x1,ch]=nd.map_coordinates(im[...,ch],[py,px],order=order,mode="nearest")
    return out
if __name__=="__main__":
    m=sys.argv[1]
    if m=="cut":
        for k in sys.argv[2:]:
            c=Car(k); a=np.clip(resample(c,np.asarray(Image.open(f"stage3/ref/v_{k}.png").convert("RGB"),float),3),0,255).astype(np.uint8); I=Image.fromarray(a); I.save(f"stage3/atlas/{k}_base.png")
            for t,(x,y) in TILES.items(): 
                w=Image.new("RGB",(TW,TH),(214,214,214)); w.paste(I.crop((x,y,min(AW,x+TW),min(AH,y+TH))),(0,0)); w.save(f"stage3/tiles/{k}_{t}_i.png")
    else:
        pre,name=sys.argv[-2:]
        for k in sys.argv[2:-2]:
            out=np.zeros((AH,AW,3)); W=np.zeros((AH,AW,1)); 
            for t,(x,y) in TILES.items():
                a=np.asarray(Image.open(f"stage3/tiles/{k}_{t}_{pre}.png").convert("RGB").resize((TW,TH),Image.LANCZOS),float); r=np.clip(np.minimum(np.arange(TW),TW-1-np.arange(TW))/110.,.001,1)[None,:,None]
                if t=="s0" or t=="t0": r=np.where(np.arange(TW)[None,:,None]<700,1,r)
                if t in("s1","t1"): r=np.where(np.arange(TW)[None,:,None]>800,1,r)
                if t in("f","r"): r=np.where(np.arange(TW)[None,:,None]<100,1e-6,1)
                h=1000 if y==0 else 1024; e=min(AW-x,TW); lim=2760 if t[0] in"st" else AW; e=min(e,lim-x); out[y:y+h,x:x+e]+=(a*r)[:h,:e]; W[y:y+h,x:x+e]+=np.broadcast_to(r,(1,TW,1))[:,:e]
            Image.fromarray(np.clip(out/np.maximum(W,1e-9),0,255).astype(np.uint8)).save(f"stage3/atlas/{k}_{name}.png")
