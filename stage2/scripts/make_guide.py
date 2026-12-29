"""街道图集 T_guide_D（8192²，下面坐标为一半尺度 4096²）：
左上 2×2 指路牌(1024×512)；左中 张贴栏 2 竖(512×768)+1 横(1024×768)；左下 2 条站名(1024×256)；
右上 4×2 海报(512×768，生图模型)；右中 2 条站名 + 2 条线路图(1024×256)；下半 4×2 横版大广告(1024×682)。
准确文字由字体排版，磨损、锈迹、水渍取自生图模型的旧铁皮/旧塑料板 tex_src2/plate*.png。全部虚构，不含真实商标。"""
import numpy as np; from PIL import Image,ImageDraw,ImageFont,ImageFilter
HT="/System/Library/Fonts/STHeiti Medium.ttc"; ST="/System/Library/Fonts/Songti.ttc"; F=lambda n,s:ImageFont.truetype(n,s); A=Image.new("RGB",(8192,8192)); W=(245,247,250); SRC="stage2/tex_src2/"
def paste(m,x,y,w,h): A.paste(m.resize((w*2,h*2),Image.LANCZOS),(x*2,y*2))
PL={}
def plate(k,w,h,i):
    if k not in PL: PL[k]=Image.open(SRC+k+".png").convert("RGB")
    p=PL[k]; c=min(p.width/w,p.height/h)*(.98-.13*(i%3)); cw,ch=int(w*c),int(h*c); r=np.random.default_rng(77+i); x=int(r.integers(0,p.width-cw+1)); y=int(r.integers(0,p.height-ch+1)) if k=="plate2" else p.height-ch if i%2 else 0
    q=p.crop((x,y,x+cw,y+ch)); q=q.transpose(Image.FLIP_LEFT_RIGHT) if i%4>1 else q; return np.asarray(q.resize((w,h),Image.LANCZOS)).astype(float)/255
def aged(m,k,i,amt=1.,fade=.12):
    """把旧板的明暗、锈色乘到版面上；最脏处漆面剥落，露出锈和底材"""
    im=np.asarray(m.convert("RGB")).astype(float)/255; p=plate(k,m.width,m.height,i); ref=np.percentile(p,80,axis=(0,1)); q=np.clip(p/ref,0,1.12); l=q.mean(2,keepdims=True); im=im*(1-fade)+fade*(.55*im.mean(2,keepdims=True)+.30)
    out=im*(1-amt+amt*q**1.35); sat=(p.max(2)-p.min(2))[...,None]; ch=np.clip((sat-.16)/.14,0,1)*np.clip((.86-l)/.2,0,1); return Image.fromarray((np.clip(out*(1-ch)+p*ch,0,1)*255).astype("u1"))
def arrow(d,x,y,s,a):
    c,q=np.cos(a),np.sin(a); R=lambda p:[(x+(u*c-v*q)*s,y+(u*q+v*c)*s) for u,v in p]; d.polygon(R([(-.16,1),(.16,1),(.16,-.15),(.48,-.15),(0,-1),(-.48,-.15),(-.16,-.15)]),fill=W)
def guide(rows,bg=(8,62,140)):
    m=Image.new("RGB",(1024,512),bg); d=ImageDraw.Draw(m); d.rounded_rectangle((12,12,1011,499),34,outline=W,width=9)
    n=len(rows)
    for i,(t,e,a,sub) in enumerate(rows):
        x=(i+.5)*1024/n; arrow(d,x,392,72,a); s=int(min(118,(1024/n-60)/len(t))); d.text((x,140),t,font=F(HT,s),fill=W,anchor="mm"); d.text((x,232),e,font=F(HT,38),fill=W,anchor="mm"); d.text((x,285),sub,font=F(HT,32),fill=(255,214,70),anchor="mm") if sub else None
        if i: d.line((i*1024/n,60,i*1024/n,452),fill=W,width=5)
    return m
G=[guide([("嘉陵路","Jialing Rd",-1.5708,""),("李子坝","Liziba",0,"2.1 km")]),guide([("朝天门","Chaotianmen",0,"两江交汇 3.4 km"),("化龙桥","Hualongqiao",1.5708,"")]),guide([("李子坝正街","Liziba Main St",0,"单行 小心弯道")]),guide([("鹅岭","Eling",-1.5708,"观景台"),("洪崖洞","Hongyadong",0,"5.0 km"),("滨江路","Riverside",1.5708,"")],(12,96,60))]
for i,m in enumerate(G): paste(aged(m.resize((2048,1024),Image.LANCZOS),"plate",i),i%2*1024,i//2*512,1024,512)
def fit(im,w,h,x=.5,y=.5):
    c=min(im.width/w,im.height/h); cw,ch=int(w*c),int(h*c); a=int((im.width-cw)*x); b=int((im.height-ch)*y); return im.crop((a,b,a+cw,b+ch))
L=lambda n:Image.open(SRC+n+".png").convert("RGB")
for i in range(8): paste(fit(L(f"poster{i}"),512,768),2048+i%4*512,i//4*768,512,768)
for i in range(8): paste(fit(L(f"board{i}"),1024,682,.5,0 if i==1 else .5),i%4*1024,2048+i//4*682,1024,682)
for i in(0,1): paste(L(f"table{i}"),i*682,3412,682,682)                      # 餐桌俯视
paste(fit(L("wall0"),512,768,.3),0,1024,512,768); paste(fit(L("wall2"),512,768),512,1024,512,768); paste(fit(L("wall1"),1024,768),1024,1024,1024,768)
ST_=(("李子坝正街","203 · 219 · 318 · 夜间 0801",(14,92,70)),("嘉陵江滨江路","104 · 210 · 261 · 观光 T05",(14,92,70)),("鹅岭公园","203 · 402 · 418",(20,70,128)),("朝天门广场","104 · 128 · 503 · 观光 T05",(20,70,128)))
def big(w,h,bg): m=Image.new("RGB",(w*2,h*2),bg); return m,ImageDraw.Draw(m)
for i,(t,l,bg) in enumerate(ST_):
    m,d=big(1024,256,bg); d.rectangle((0,392,2048,512),fill=(240,196,40)); d.text((80,200),t,font=F(HT,208),fill=W,anchor="lm"); d.text((1968,200),"公交站",font=F(HT,108),fill=W,anchor="rm"); d.text((80,452),l,font=F(HT,76),fill=(20,30,30),anchor="lm")
    paste(aged(m,"plate2",i,.9),i%2*1024+i//2*2048,1792-i//2*256,1024,256)
for i,(no,col,N) in enumerate((("203",(196,40,36),"朝天门 小什字 临江门 黄花园 大溪沟 上清寺 牛角沱 李子坝 化龙桥 红岩村 沙坪坝".split()),("T05",(20,120,90),"朝天门广场 洪崖洞 滨江路 嘉陵桥 桂花园 李子坝 鹅岭 佛图关 大坪".split()))):
    m,d=big(1024,256,(238,240,238)); d.rectangle((0,0,2048,96),fill=col); d.text((40,48),no+" 路",font=F(HT,76),fill=W,anchor="lm"); d.text((2008,48),"首班 06:00  末班 22:30  票价 2 元",font=F(HT,44),fill=W,anchor="rm"); d.line((90,190,1958,190),fill=col,width=12)
    for j,t in enumerate(N):
        x=90+j*1868/(len(N)-1); on=t=="李子坝"; q=22 if on else 14; d.ellipse((x-q,190-q,x+q,190+q),fill=(240,196,40) if on else W,outline=col,width=6)
        for k_,ch in enumerate(t): d.text((x,240+k_*50),ch,font=F(HT,46),fill=col if on else (40,44,48),anchor="mm")
    paste(aged(m,"plate2",7+i,1.),2048+i*1024,1792,1024,256)
A.save("stage2/tex/T_guide_D.png"); A.resize((2000,2000),Image.LANCZOS).save("/tmp/guide.jpg",quality=90)
