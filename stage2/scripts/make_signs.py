"""店招图集 T_signs_D（4096²）：上半 4×8 横招(1024×256)，下半 16 竖招(256×2048)。取自生图模型的招牌联系表 signs0-2、vsigns0-1，按黑色分隔线自动切格。"""
import numpy as np; from PIL import Image
SRC="stage2/tex_src2/"; L=lambda n:np.asarray(Image.open(SRC+n+".png").convert("RGB")).astype(float)
def runs(dark,n,total):
    """由暗线占比找 n 格；找不到就等分"""
    e=[0]; k=total/n
    for i in range(1,n):
        c=int(i*k); w=int(k*.22); s=dark[c-w:c+w]; e.append(c-w+int(np.average(np.arange(len(s)),weights=np.where(s>=s.max()*.92,1.,0))))
    return e+[total]
def trim(c,th=26):
    """去掉四周残余黑线"""
    g=c.max(2); y0,y1,x0,x1=0,g.shape[0],0,g.shape[1]; H,W=g.shape
    while y0<H*.12 and (g[y0]<th).mean()>.55: y0+=1
    while y1>H*.88 and (g[y1-1]<th).mean()>.55: y1-=1
    while x0<W*.12 and (g[:,x0]<th).mean()>.55: x0+=1
    while x1>W*.88 and (g[:,x1-1]<th).mean()>.55: x1-=1
    return c[y0+2:y1-2,x0+2:x1-2]
def cells(n,r,c):
    a=L(n); d=(a.max(2)<26).astype(float); ys=runs(d.mean(1),r,a.shape[0]); xs=runs(d.mean(0),c,a.shape[1]); return [trim(a[ys[i]:ys[i+1],xs[j]:xs[j+1]]) for i in range(r) for j in range(c)]
A=Image.new("RGB",(4096,4096)); I=lambda c,w,h:Image.fromarray(c.astype("u1")).resize((w,h),Image.LANCZOS)
H=[c for k in range(3) for c in cells(f"signs{k}",5,2)]; H+=[H[3],H[17]]
for i,c in enumerate(H[:32]): A.paste(I(c,1024,256),(i%4*1024,i//4*256))
for i,c in enumerate(cells("vsigns0",1,8)+cells("vsigns1",1,8)): A.paste(I(c,256,2048),(i*256,2048))
A.save("stage2/tex/T_signs_D.png"); A.resize((1800,1800),Image.LANCZOS).save("/tmp/signs.jpg",quality=90)
