"""从原始资料提取前后视进气和牌照口。仅在更新参考时运行，禁止覆盖已校准轮廓。"""
from build_car import *
from pathlib import Path
class Source:
    def __init__(s,c):
        s.c=c; k=c.k; seg=np.asarray(Image.open(f"stage3/ref/seg_{k}.png").convert("RGB"),float)
        hot=np.zeros((AH,AW),np.float32)-1; lab=np.zeros((AH,AW),np.uint8); R=resample(c,np.eye(NL,dtype=np.float32)[c.lab],1) if False else None
        for i in range(NL):
            m=resample(c,(c.lab==i).astype(np.float32)[...,None],1)[...,0]; m=nd.gaussian_filter(m,1.6); b=m>hot; lab[b]=i; hot[b]=m[b]
        # 分割图把接缝画错的地方，按参考照片上的真实缝线改（图集像素）
        if k=="fd3s":
            I_=Image.new("L",(AW,AH)); ImageDraw.Draw(I_).polygon([(1500,1520),(1627,1520),(1640,1506),(1680,1500),(2000,1500),(2182,1508),(2373,1640),(2385,1735),(2400,1840),(2404,1910),(2398,2047),(1500,2047)],fill=255); u_=np.asarray(I_)>0; h_=(lab==ID["hood"])&~u_; h_[:1000]=False; h_[:,2760:]=False; w_=np.arange(AW)[None]<2310; lab[h_&w_]=ID["fender"]; lab[h_&~w_]=ID["bumper"]
        if k=="r34":                                                         # 分割图漏标了后视镜：按画面补
            h0=np.asarray(Image.open(f"stage3/atlas/{k}_hd.png").convert("RGB"),float)
            for x0,x1,y0,y1 in((2906,3004,274,362),(3862,3958,274,362),(1583,1674,1394,1478)): q=h0[y0:y1,x0:x1]; bg_=np.median(q.reshape(-1,3)[(q.max(2)-q.min(2)).ravel()<12],0); lab[y0:y1,x0:x1][nd.binary_opening(np.abs(q-bg_).max(2)>26,np.ones((3,3)))]=ID["mirror"]
        if k=="nsx": q_=lab[563:700,2760:]; q_[q_==ID["hood"]]=ID["bumper"]
        s.raw=lab.copy()
        if k=="golf2": t=lab[1000:,:int(OX+.62*P)]; t[t==ID["trunk"]]=ID["glass"]     # 俯视里后风挡被误标成尾门
        # 车牌：正中、长方、满
        for v in("front","rear"):
            ox,oy,a,b=region(c)[v]; y0,y1=(0,1000) if v=="front" else (1000,2048); l,n=nd.label(lab[y0:y1,2760:]==ID["grille"])
            for q,sl in enumerate(nd.find_objects(l)):
                h,w=[(t.stop-t.start)/P for t in sl]; cx=(sl[1].start+sl[1].stop)/2+2760-ox
                if .30<w<.62 and .07<h<.18 and abs(cx)/P<.06 and (l[sl]==q+1).mean()>.93: lab[y0:y1,2760:][l==q+1]=PLATE
        # 轮罩圈外的 wheel 标签当黑色件；圈内在几何上开孔
        bad=np.isin(lab,[ID[t] for t in("bg","wing","mirror")]); yy,xx=np.mgrid[0:AH,0:AW]
        ox,oy,a,b=region(c)["side"]; u,w=(xx-ox)/P,(oy-yy)/P; inside=np.zeros(lab.shape,bool)
        for q,rr in zip(c.wx,c.R): inside|=(yy<1000)&(xx<2760)&(np.hypot(u-q,w-rr)<rr+.03)
        lab[(lab==ID["wheel"])&~inside]=BLK
        gm=np.zeros(lab.shape,bool); uu=np.clip(u,0,c.L); sm=(yy<1000)&(xx<2760); gm[:1000,:2760]=((lab==ID["mirror"])&(u<c.wspan[1]-.03)&(w>np.interp(uu,c.x,c.zl)+.004)&(w<np.interp(uu,c.x,c.zT)-.05))[:1000,:2760]; lab[gm]=ID["glass"]
        ytop=(1920-yy)/P; tm=(yy>=1000)&(xx<2760)&(lab==ID["grille"])&(ytop>.82*np.interp(uu,c.x,c.yW)); bad|=tm
        s.newlamp=k in lampdef.R
        if s.newlamp:
            e=np.isin(lab,[ID['headlight'],ID['taillight']]); bad|=nd.binary_dilation(e,iterations=13)
            for q in lampdef.ERASE.get(k,[]): bad[q[2]:q[3],q[0]:q[1]]=True
            if k in lampdef.POP:                                              # 贴图上画的灯盖缝抹掉，改由真实切缝表现
                I_=Image.new("L",(AW,AH)); pl_=[(OX+(c.L-a_)*P,1920-b_*P) for a_,b_ in lampdef.POP[k]["p"]]; ImageDraw.Draw(I_).line(pl_+pl_[:2],fill=255,width=20); bad|=np.asarray(I_)>0
        elif k=='r35': bad|=nd.binary_dilation((yy>=1000)&(xx<2760)&(lab==ID['headlight']),iterations=16)      # 俯视画的灯与前/侧视对不上，只留前/侧视那份
        hd=np.asarray(Image.open(f"stage3/atlas/{k}_hd.png").convert("RGB"),float)
        bgc=np.median(hd[lab==ID["bg"]],0); pl=np.isin(lab,[ID[t] for t in("hood","door","fender","roof","trunk","quarter","bumper","skirt")]); rf=np.median(hd[pl],0)
        if np.abs(rf-bgc).max()>60:
            bad|=nd.binary_dilation(pl&(np.abs(hd-bgc).max(2)<22)&nd.binary_dilation(lab==ID["bg"],iterations=45),iterations=5)      # 标签比画面轮廓大出来的白边
            nb=np.abs(hd-bgc).max(2)<20                                       # 画面里真正的背景（连到图边的浅灰）凡被标成车身的都要补色
            for x0,x1,y0,y1 in((0,2760,0,1000),(0,2760,1000,2048),(2760,4096,0,1000),(2760,4096,1000,2048)):
                l,n=nd.label(nb[y0:y1,x0:x1]); z=np.bincount(l.ravel()); z[0]=0; bad[y0:y1,x0:x1]|=nd.binary_dilation(np.isin(l,np.where(z>6000)[0])&(l>0),iterations=5)
        lab2=lab.copy(); nm=np.asarray(Image.open(f"stage3/atlas/{k}_nm.png").convert("RGB"),float)
        hd2,nm2=hd.copy(),nm.copy(); badt=nd.binary_dilation(bad,iterations=3)|(nd.binary_dilation(inside,iterations=2)&False)
        for x0,x1,y0,y1 in((0,2760,0,1000),(0,2760,1000,2048),(2760,4096,0,1000),(2760,4096,1000,2048)):
            S=(slice(y0,y1),slice(x0,x1)); wh=lab[S]==ID["wheel"]
            i=nd.distance_transform_edt(bad[S]|wh,return_distances=False,return_indices=True); lab2[S]=lab[S][i[0],i[1]]
            i=nd.distance_transform_edt(badt[S]|nd.binary_dilation(wh,iterations=4),return_distances=False,return_indices=True); m=badt[S]|nd.binary_dilation(wh,iterations=4)
            for src,dst in((hd,hd2),(nm,nm2)): f=src[S][i[0],i[1]]; g=nd.gaussian_filter(f,(5,5,0)); dst[S]=np.where(m[...,None],g,src[S])
        for q in lampdef.ERASE.get(k,[]):
            if len(q)>4: lab2[q[2]:q[3],q[0]:q[1]]=ID[q[4]]
        if k=="evo9": q_=lab2[:1000,2760:]; q_[q_==PLATE]=ID["grille"]                # 牌照挡住半边进气口：移走，按进气网做
        if k=="p406": q_=lab2[575:662,2900:3960]; q_[q_==ID["grille"]]=ID["bumper"]; q_=lab2[626:704,3258:3598]; q_[:]=PLATE
        if k=="p406": q_=lab2[575:720]; q_[(q_==ID["grille"])&((xx[575:720]>3960)|((xx[575:720]>2760)&(xx[575:720]<2900)))]=ID["bumper"]
        if k in("p406","golf2"): q_=lab2[1690:1830,3560:3900]; q_[q_==ID["grille"]]=ID["bumper"]
        # 前/后牌照：把和进气口粘在一起的 T 形凸起还给保险杠，再单独划出规整牌照位 (凸起框, 牌照框)
        for bump,pr in lampdef.PLT.get(k,[]):
            if bump: x0,x1,y0,y1=bump; rc_=np.median(hd2[max(y0-6,0):y1,x0-40:x0-14].reshape(-1,3),0); rc_=rc_ if rc_.max()<90 else rf; q_=lab2[y0-6:y1,x0-10:x1+10]; q_[:]=ID["bumper"]; hd2[y0-6:y1,x0-10:x1+10]=rc_; nm2[y0-6:y1,x0-10:x1+10]=[127.5,127.5,255]
        if k=="nsx": lab2[690:793,3214:3642]=ID["grille"]
        for bump,(x0,x1,y0,y1) in lampdef.PLT.get(k,[]): lab2[y0:y1,x0:x1]=PLATE
        if k=="f40":                                                         # 侧窗下沿拉直
            ln=434+(xx-900)*(476-434)/740.; b_=(yy<1000)&(xx>880)&(xx<1636); q=b_&(yy>ln-14)&(yy<=ln); lab2[q&(xx>1100)|q&(xx<1092)]=ID["glass"]; q=b_&(yy>ln)&(yy<ln+16)&np.isin(lab2,[ID["glass"],ID["grille"],ID["quarter"],ID["door"]]); lab2[q]=np.where(xx[q]>1095,ID["door"],ID["quarter"])
        RC=dict(e30m3=(.728,489,601),golf2=(.690,462,583)).get(k)
        if RC: I_=Image.new("L",(AW,AH)); ImageDraw.Draw(I_).rounded_rectangle((3428-RC[0]*P,RC[1],3428+RC[0]*P,RC[2]),18,fill=255); u_=np.asarray(I_)>0; w_=(lab2==ID["grille"])&(yy>440)&(yy<620)&(xx>2760)&~u_; lab2[w_&(yy<530)]=ID["hood"]; lab2[w_&(yy>=530)]=ID["bumper"]; lab2[u_]=ID["grille"]; hd2[w_]=rf
        for x0,x1,y0,y1 in((0,2760,0,1000),(0,2760,1000,2048),(2760,4096,0,1000),(2760,4096,1000,2048)):      # 分件边线去锯齿（高斯投票）
            q_=lab2[y0:y1,x0:x1]; hot=np.zeros(q_.shape,np.float32); nw=q_.copy()
            for t in np.unique(q_): h_=nd.gaussian_filter((q_==t).astype(np.float32),3.2 if t in(ID["glass"],ID["grille"],ID["roof"]) else 2.0); b_=h_>hot; nw[b_]=t; hot[b_]=h_[b_]
            lab2[y0:y1,x0:x1]=nw
        q_=lab2[:1000,:2760]; gl_=nd.binary_dilation(q_==ID["glass"],iterations=5); l,_n=nd.label(q_==ID["grille"]); near_=nd.distance_transform_edt(~np.isin(q_,[ID["door"],ID["quarter"],ID["fender"]]),return_distances=False,return_indices=True)
        for i,sl in enumerate(nd.find_objects(l)):                          # 侧窗下沿的细黑条：不单独成块，并进下面的板件，只留颜色
            if sl is None: continue
            m_=l[sl]==i+1; h_=(sl[0].stop-sl[0].start)/P; w_=(sl[1].stop-sl[1].start)/P
            if m_.sum()/max(1,sl[1].stop-sl[1].start)/P<.045 and abs((900-(sl[0].start+sl[0].stop)/2)/P-c.zbelt)<.08 and (gl_[sl]&m_).any(): q_[sl][m_]=q_[near_[0][sl][m_],near_[1][sl][m_]]
        s.lab=lab2; s.bad=bad; s.zmap={}; s.dT=nd.distance_transform_edt(np.pad(lab2[1000:2048,:2760]==ID["glass"],((0,40),(0,0)),mode="edge"))[:1048]/P
        # 侧视与前/后视的高度配准：同名标签的上下沿对齐，消掉接缝错位
        def edge(v,n,side,rng):
            """标签 n 在列范围内的上沿/下沿高度（中位或极值）"""
            ox,oy,a,b=region(None)[v]; y0=1000 if v=="rear" else 0; y1=2048 if v=="rear" else 1000; o=[]
            for u in rng:
                j=np.where(lab2[y0:y1,int(np.clip(ox+a*u*P,0,AW-1))]==ID[n])[0]
                if len(j)>12: o.append((oy-y0-(j[0] if side else j[-1]))/P)
            return o
        for v,e in(("front",1),("rear",-1)):
            ln="headlight" if e>0 else "taillight"; X=np.arange(.02,.75,.01); X=c.L-X if e>0 else X; Yr=np.r_[np.arange(.25,.97,.015)]*c.W/2; Yr=Yr if v=="front" else -Yr; pr=[]
            for n,sd,fn in((ln,0,min),):
                A_,B_=edge("side",n,sd,X),edge(v,n,sd,Yr)
                if len(A_)>4 and len(B_)>4: pr.append((fn(A_),fn(B_)-fn(A_)))
            A_,B_=edge("side","bumper",1,X[8:30]),edge(v,"bumper",1,[q for q in Yr if .5<abs(q)/(c.W/2)<.78])
            if len(A_)>4 and len(B_)>4: pr.append((np.median(A_),np.median(B_)-np.median(A_)))
            pr=[q for q in pr if abs(q[1])<.07]; d=float(np.median([q[1] for q in pr])) if pr else 0.
            if len(pr)>=2:                                                   # 斜率只在三点一致时启用
                z_=np.array([q[0] for q in pr]); y_=np.array([q[1] for q in pr]); keep=np.abs(y_-d)<.02; d=float(y_[keep].mean()) if keep.any() else d
            s.zmap[v]=([0,.12,.95,1.2],[d,d,d,0]); print(v,"配对",[(round(float(a),3),round(float(b),3)) for a,b in pr],"取",round(d,3))
        print(k,"接缝配准",{v:np.round(m[1],3).tolist() for v,m in s.zmap.items()})
        s.ref=rf

def extract(k,out):
    out=Path(out)
    out.mkdir(exist_ok=True,parents=True)
    a=Source(Car(k))
    tags=a.lab[:,2760:]
    image=np.where(np.isin(tags,[ID["grille"],PLATE]),tags,0).astype(np.uint8)
    Image.fromarray(image).save(out/f'{k}.png')
    (out/f'{k}.json').write_text(json.dumps(dict(zmap=a.zmap,ref=a.ref.tolist()),indent=1))
if __name__=='__main__':
    for k in sys.argv[2:]:extract(k,sys.argv[1])
