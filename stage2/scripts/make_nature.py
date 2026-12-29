"""树叶簇、人行道砖、玻璃幕墙贴图（源图 tex_src2/bough1-2、paver2、curtain）。在 make_tex.py 之后运行，覆盖 T_leaf1/2_D、T_paver_D/N，新增 T_curtain_D"""
import numpy as np, scipy.ndimage as nd; from PIL import Image
S="stage2/tex_src2/"; O="stage2/tex/"; L=lambda n:np.asarray(Image.open(S+n+".png").convert("RGB")).astype(float)
src=open("stage2/scripts/make_tex.py").read(); exec("\n".join(src[src.index(a):src.index(b)] for a,b in(("def flat","def normal"),("def normal","im=Image.open(S+\"tile"))))
def period(a,m=60):
    """找砖缝对齐的周期再接缝：两轴各取相关性最高的错位量"""
    for ax in(0,1):
        a=np.moveaxis(a,ax,0); n=len(a); g=a.mean(2)-nd.gaussian_filter(a.mean(2),25); c=[(np.corrcoef(g[:m*2].ravel(),g[l:l+m*2].ravel())[0,1],l) for l in range(int(n*.72),n-m*2)]; k,l=max(c); print("周期",ax,l,"相关 %.2f"%k)
        w=(.5-.5*np.cos(np.linspace(0,np.pi,m)))[:,None,None]; h=a[:l].copy(); h[:m]=a[l:l+m]*(1-w)+a[:m]*w; a=np.moveaxis(h,0,ax)
    return a
p=flat(period(L("paver2")),k=.85); p=np.asarray(Image.fromarray(np.clip(p,0,255).astype("u1")).resize((2048,2048),Image.LANCZOS)).astype(float); save(p,"T_paver_D"); save(normal(p,4),"T_paver_N")
for i,(n,gn) in enumerate((("bough1",(.80,.92,.72)),("bough2",(.72,.86,.66)))):
    a=np.asarray(Image.open(S+n+".png").convert("RGB").resize((2048,2048),Image.LANCZOS)).astype(float); m=np.minimum(a[...,0],a[...,2])-a[...,1]; al=1-np.clip((m-4)/45,0,1); al=nd.grey_erosion(al,3); keep=al>.93; ix=nd.distance_transform_edt(~keep,return_distances=False,return_indices=True); c=a[ix[0],ix[1]]
    c[...,1]=np.maximum(c[...,1],np.maximum(c[...,0]*.90,c[...,2]*1.12)); c=c*np.array(gn)                                         # 去洋红溢色
    im=Image.fromarray(np.dstack([np.clip(c,0,255),al*255]).astype("u1")); cv=(al>.5).mean(); im.save(O+f"T_leaf{i+1}_D.png"); print(n,"覆盖 %.2f"%cv,(c*al[...,None]).sum((0,1))/al.sum())
c=L("curtain"); c=flat(c,k=.5); save(c,"T_curtain_D",(2048,2048))
