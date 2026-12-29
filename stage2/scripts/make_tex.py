"""源图 → 可平铺漫反射(D)+法线(N)；枝叶抠图；窗/店面图集；中文招牌图集（字体排版，店名虚构）。输出 stage2/tex/"""
import numpy as np, os
from PIL import Image,ImageDraw,ImageFont,ImageFilter
from scipy import ndimage as nd
S="stage2/tex_src/"; O="stage2/tex/"; rng=np.random.default_rng(3)
def load(k,s): return np.asarray(Image.open(S+k+".png").convert("RGB").resize(s,Image.LANCZOS)).astype(float)
def seam(a,b=.16):
    """把边缘 b 部分与对侧重叠混合，结果尺寸变小但四向无缝"""
    for ax in(0,1):
        a=np.moveaxis(a,ax,0); n=len(a); m=int(n*b); w=(.5-.5*np.cos(np.linspace(0,np.pi,m)))[:,None,None]
        h=a[m:].copy(); h[-m:]=a[n-m:]*(1-w)+a[:m]*w; a=np.moveaxis(h,0,ax)
    return a
def flat(a,s=.18,k=.75):
    """去掉大尺度明暗，减少重复感"""
    l=a.mean(2,keepdims=True); g=nd.gaussian_filter(l,(len(a)*s,a.shape[1]*s,0),mode="wrap"); return a*(1+k*(l.mean()/g-1))
def normal(a,st):
    l=nd.gaussian_filter(a.mean(2),.7,mode="wrap")/255; h=l+1.5*nd.gaussian_filter(l,3,mode="wrap"); dx=(np.roll(h,-1,1)-np.roll(h,1,1))*st; dy=(np.roll(h,-1,0)-np.roll(h,1,0))*st
    n=np.dstack([-dx,-dy*-1*-1,np.ones_like(h)]); return (n/np.linalg.norm(n,axis=2,keepdims=True)*.5+.5)*255   # DirectX：绿通道朝下
def save(a,n,s=None):
    im=Image.fromarray(np.clip(a,0,255).astype(np.uint8)); (im.resize(s,Image.LANCZOS) if s else im).save(O+n+".png")
im=Image.open(S+"tile.png").convert("RGB"); W,H=im.size; t=np.asarray(im).astype(float)
# 瓷砖缺块：用左侧整砖覆盖。位置由暗色块自动检测
lum=nd.gaussian_filter(t.mean(2),5); lab,k=nd.label(lum<np.median(lum)-45); c=0
for sl in nd.find_objects(lab):
    h,w=sl[0].stop-sl[0].start,sl[1].stop-sl[1].start
    if h>W*.02 and w>W*.012 and h<H*.3 and w<W*.1:
        y0,y1,x0,x1=max(sl[0].start-14,0),min(sl[0].stop+14,H),max(sl[1].start-14,0),min(sl[1].stop+14,W); d=(x1-x0)+40; src=x0-d if x0-d>0 else x0+d; t[y0:y1,x0:x1]=t[y0:y1,src:src+x1-x0]; c+=1
print("瓷砖修补",c); Image.fromarray(t.astype(np.uint8)).save("/tmp/tile_fix.png")
for k,st,fl in(("asphalt",5,.95),("concrete",5,.55),("tile",4,.85),("plaster",4,.85),("ground",7,.85),("rock",7,.6),("paver",4,.8)):
    im=Image.open("/tmp/tile_fix.png" if k=="tile" else S+k+".png").convert("RGB"); r=im.size[1]/im.size[0]
    a=np.asarray(im.resize((2400,int(2400*r)),Image.LANCZOS)).astype(float)
    if k=="plaster": a=255-(255-a)*.8
    a=flat(a[:int(len(a)*2/3)] if k=="paver" else seam(a),k=fl);   # 地砖按整砖周期裁切
    a=np.asarray(Image.fromarray(np.clip(a,0,255).astype(np.uint8)).resize((2048,1024 if r<.8 else 2048),Image.LANCZOS)).astype(float); save(a,f"T_{k}_D"); save(normal(a,st),f"T_{k}_N"); print(k,im.size,a.mean((0,1)).round())
for i,k in enumerate(("leaf1","leaf2")):
    a=load(k,(1024,1024)); R,G,B=a.transpose(2,0,1); m=np.minimum(R,B)-G; al=1-np.clip((m-5)/50,0,1); al=nd.grey_erosion(al,3); keep=al>.9; idx=nd.distance_transform_edt(~keep,return_distances=False,return_indices=True); c=a[idx[0],idx[1]]
    if i: c=c*np.array([.62,.72,.6])
    save(np.dstack([c,al*255]),f"T_{k}_D"); print(k,"覆盖 %.2f"%(al>.5).mean())
save(load("mural",(2048,1024)),"T_mural_D")
for k in("windows","shops"): save(load(k,(2048,1024)),f"T_{k}_D")
# 水面法线：多频周期噪声
N=1024; f=np.fft.fftfreq(N)*N; q=np.hypot(*np.meshgrid(f,f)); sp=np.where((q>3)&(q<140),np.maximum(q,1)**-1.7,0); h=np.real(np.fft.ifft2(np.fft.fft2(rng.standard_normal((N,N)))*sp)); h/=h.std(); dx=(np.roll(h,-1,1)-np.roll(h,1,1)); dy=(np.roll(h,-1,0)-np.roll(h,1,0)); n=np.dstack([-dx*1.6,-dy*1.6,np.ones_like(h)]); save((n/np.linalg.norm(n,axis=2,keepdims=True)*.5+.5)*255,"T_water_N")
q[0,0]=1; g=np.real(np.fft.ifft2(np.fft.fft2(rng.standard_normal((N,N)))*np.where(q<200,q**-1.5,0))); g=(g-g.min())/(g.max()-g.min()); save(np.dstack([g]*3)*255,"T_noise")
# 招牌：上半 4×8 横招(512×128)，下半 16 竖招(128×1024)
HT="/System/Library/Fonts/STHeiti Medium.ttc"; ST="/System/Library/Fonts/Songti.ttc"
Hn="老坝子火锅 临江小面 山城烟酒 康民大药房 阿嬢豆花饭 川香串串 坡坎便利店 两江茶楼 梯坎理发 渝味江湖菜 好又来超市 顺发五金 鑫鑫水果 夜归人烧烤 嘉陵宾馆 旧时光书店 星河KTV 陈三抄手 晨光早点 老街冷饮 金鱼面庄 福满楼 阿杰汽修 雾都咖啡 小巷酸辣粉 洪福珠宝 一家亲饭店 江畔足浴 天天彩票 速印图文 棒棒面馆 巴适网咖".split()
Vn="重庆老火锅 临江小面 雾都茶楼 山城旅馆 夜市烧烤 星河KTV 康民药房 江湖菜馆 按摩足浴 串串香王 便民超市 牙科诊所 棋牌茶室 理发美容 住宿停车 水果鲜花".split()
C=[((150,12,18),(255,225,120)),((10,92,70),(255,255,240)),((245,240,228),(190,20,20)),((16,40,120),(255,255,255)),((18,18,22),(255,60,140)),((18,18,22),(60,235,255)),((225,120,10),(255,255,255)),((95,20,110),(255,230,90)),((18,18,22),(255,170,40)),((235,190,20),(140,10,10))]
A=Image.new("RGB",(2048,2048))
def sign(txt,w,h,i,vert):
    bg,fg=C[(i*7+(3 if vert else 0))%len(C)]; m=Image.new("RGB",(w,h),bg); d=ImageDraw.Draw(m); fn=HT if i%3 else ST; d.rectangle((3,3,w-4,h-4),outline=fg,width=4 if bg[0]<30 else 2)
    if vert:
        n=len(txt); s=int(min(100,(h-60)/n*.92)); f=ImageFont.truetype(fn,s)
        for j,ch in enumerate(txt): d.text((w/2,40+(j+.5)*(h-80)/n),ch,font=f,fill=fg,anchor="mm")
    else:
        s=int(min(92,(w-50)/len(txt)*.95)); f=ImageFont.truetype(fn,s); d.text((w/2,h*.47),txt,font=f,fill=fg,anchor="mm"); d.text((w/2,h-14),["全天营业","欢迎光临","地道重庆味","电话 023-0000"][i%4],font=ImageFont.truetype(HT,15),fill=fg,anchor="mm")
    if bg[0]<30: g=m.filter(ImageFilter.GaussianBlur(9)); m=Image.fromarray(np.clip(np.asarray(m).astype(int)+np.asarray(g)*.9,0,255).astype(np.uint8))
    return m
for i,x in enumerate(Hn): A.paste(sign(x,512,128,i,0),(i%4*512,i//4*128))
for i,x in enumerate(Vn): A.paste(sign(x,128,1024,i,1),(i*128,1024))
# T_signs_D 改由 make_signs.py（生图模型招牌）输出，这里的 A 只作备用
m=Image.new("RGB",(1024,256),(0,0,0)); d=ImageDraw.Draw(m); d.text((512,95),"李子坝站",font=ImageFont.truetype(HT,170),fill=(255,255,255),anchor="mm"); d.text((512,215),"Liziba Station",font=ImageFont.truetype(HT,56),fill=(255,255,255),anchor="mm"); m.save(O+"T_station_D.png")
F=[f"T_{k}_D" for k in("asphalt","concrete","tile","plaster","ground","rock","paver")]; W=Image.new("RGB",(1800,1500))
for i,k in enumerate(F): 
    t=Image.open(O+k+".png"); t=t.resize((300,300*t.size[1]//t.size[0])); 
    for a in range(2):
        for b in range(2 if t.size[1]>200 else 4): W.paste(t.crop((0,0,300,min(300,t.size[1]))).resize((220,220*t.size[1]//300)),(i%4*450+a*220,i//4*450+b*(220*t.size[1]//300)))
W.paste(A.resize((550,550)),(1240,900)); W.paste(Image.open(O+"T_leaf1_D.png").convert("RGBA").resize((400,400)),(0,1000)); W.save("/tmp/tex.jpg")
