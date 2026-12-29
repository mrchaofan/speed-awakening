"""从独立 GLB 重组的原厂车，与完整项目四视参考对照。绝不回写参考或据此逐像素裁切。
先仅从参考确定比例尺，再沿用原轴距校正。返回的是两份投影的差异，非实车加工误差。
"""
import argparse, json
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import scipy.ndimage as nd
from scipy.spatial import cKDTree
import assemble, ortho, shell

# 仅在参考可辨明的主视角衡量部件投影。把上翻灯盖视为灯盖，另外保留真实灯组。
COMPARE={
    'side':{'door':['Door','DoorRear'],'glass':['Glass'],'fender':['Fender']},
    'top':{'hood':['Hood','PopUp'],'glass':['Glass'],'trunk':['Trunk']},
    'front':{'headlight':['LampF'],'glass':['Glass']},
    'rear':{'taillight':['LampR'],'trunk':['Trunk'],'glass':['Glass']}}
LABELS={'side':'侧视','top':'俯视','front':'正视','rear':'后视'}
REF=(0,127,99)
MODEL=(221,53,47)

def font(size):
    for f in ('/System/Library/Fonts/STHeiti Medium.ttc','/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
              'C:/Windows/Fonts/msyh.ttc','DejaVuSans.ttf'):
        try:return ImageFont.truetype(f,size)
        except OSError:pass
    return ImageFont.load_default()

def end_scale(car,view,split):
    """正、后视原标定按版面留边裁切。参考画得偏大时轮胎底部落在裁切框外，比例尺随之偏小。
    仅当完整分割里的轮胎确实低于原地面线 10 mm 以上，才用整车的顶、底与全宽重定比例。只读参考，不看模型。"""
    (ox,sx),(oy,sy)=getattr(car,'m'+view)
    y0,y1,x0=split
    lab=car.lab[y0:y1,x0:]
    rows=np.flatnonzero((lab==shell.ID['wheel']).sum(1)>10)
    if not len(rows) or y0+rows[-1]+1-oy<.010*abs(sy):return (ox,sx),(oy,sy),False
    roof=oy+car.H*sy;ground=y0+rows[-1]+1
    body=nd.binary_opening(~np.isin(lab,[shell.ID[t] for t in ('bg','wing','mirror')]),np.ones((4,4)))
    part,_=nd.label(body);size=np.bincount(part.ravel());size[0]=0
    # 镜臂常被标成车身色，全宽只取窗台以下。
    low=(part==size.argmax())&(np.arange(y0,y1)[:,None]>ground-.55*(ground-roof))
    cols=np.flatnonzero(low.sum(0)>3)
    width=(cols[-1]+1-cols[0])/car.W
    return (x0+(cols[0]+cols[-1]+1)/2,np.sign(sx)*width),(ground,-(ground-roof)/car.H),True

def reference(car,image,view,size,center,ppm,legacy=False):
    """从完整 v_ 和 seg_ 取相同像素，不使用截断的半幅 top 图集。"""
    r,t=ortho.VIEWS[view];w,h=size
    u=np.dot(center,r)+(np.arange(w)-(w-1)/2)/ppm
    z=np.dot(center,t)-(np.arange(h)-(h-1)/2)/ppm
    if view in ('side','top'):
        u=np.interp(u,[-1,0,*car.wx,car.L,car.L+1],[-1,0,*car.wraw,car.L,car.L+1])
    if view=='rear':u=-u
    # 用原图上的空白行和空白列分隔四个视图。即使镜壳与车身不连通也保留。
    rows=np.flatnonzero(~np.any(car.lab,axis=1))
    split_y=rows[np.argmin(np.abs(rows-.476*car.ih))]
    lower=view in ('top','rear')
    row_span=car.lab[split_y:] if lower else car.lab[:split_y]
    cols=np.flatnonzero(~np.any(row_span,axis=0))
    plan=car.mtop if lower else car.mside
    face=car.mrear if lower else car.mfront
    xend=plan[0][0]+car.L*plan[0][1]
    xstart=face[0][0]-.52*car.W*abs(face[0][1])
    split_x=cols[np.argmin(np.abs(cols-(xend+xstart)*.5))]
    if not .45*car.iw<split_x<.8*car.iw or not .37*car.ih<split_y<.57*car.ih:
        raise ValueError(car.k+' 分栏需核对')
    (ox,sx),(oy,sy)=getattr(car,'m'+view)
    refit=False
    if view in ('front','rear') and not legacy:
        span=(split_y,car.ih) if lower else (0,split_y)
        (ox,sx),(oy,sy),refit=end_scale(car,view,(*span,split_x))
    # AE86 俯视图用同一种棕色把鸭尾、后杠两侧转角和后杠外沿标成 wing。
    # 以原参考连通车辆的两个端点定总长。模型、分件投影及测得偏差都不参与标定。
    if car.k=='ae86' and view=='top' and not legacy:
        sheet,(local_x,_),_=car.itop
        ends=np.flatnonzero((sheet!=shell.ID['bg']).sum(0)>3)
        ox=ox-local_x+ends[0]
        sx=(ends[-1]+1-ends[0])/car.L
    ix=ox+u*sx
    iy=oy+z*sy
    y,x=np.broadcast_arrays(iy[:,None],ix[None,:])
    coords=[y,x]
    rgb=np.stack([nd.map_coordinates(a,coords,order=1,mode='constant',cval=214)
                  for a in np.moveaxis(image,2,0)],2)
    lab=nd.map_coordinates(car.lab,coords,order=0,mode='constant',cval=0)
    margin=((x<split_x) if view in ('front','rear') else (x>=split_x))|((y<split_y) if lower else (y>=split_y))
    lab[margin]=0
    rgb[margin]=214
    return rgb,lab,dict(origin=[float(ox),float(oy)],px_per_m=[float(sx),float(sy)],
                        sheet_crop_origin=[int(split_x),int(split_y)],refit=bool(refit))

def outline(m):
    return m & ~nd.binary_erosion(m,np.ones((3,3)))

def silhouette(m,holes=True):
    m=nd.binary_closing(m,np.ones((3,3)))
    if holes:m=nd.binary_fill_holes(m)
    return m

def compare(a,b,ppm):
    if a.sum()<75 or b.sum()<75:return dict(status='insufficient',reference_pixels=int(a.sum()),model_pixels=int(b.sum()))
    x,y=np.argwhere(outline(a)),np.argwhere(outline(b))
    ds=np.r_[cKDTree(x).query(y)[0],cKDTree(y).query(x)[0]]*1000./ppm
    return dict(iou=round(float((a&b).sum()/(a|b).sum()),4),
                median_mm=round(float(np.median(ds)),2),p95_mm=round(float(np.percentile(ds,95)),2),
                max_mm=round(float(ds.max()),2),reference_pixels=int(a.sum()),model_pixels=int(b.sum()))

def interpretation(k,view,part,stats):
    """保留未经修饰的差异值，同时标出两边的物理含义。"""
    if stats.get('status')=='insufficient':return '该视角至少一方不可分辨，不能评定'
    if view=='side' and part=='door':return '门外板与门框同属车门总成，辅助标注未必包含窗框'
    if view=='side' and part=='fender':return '真实前翼止于 A 柱根部，分割可能连到柱顶或前杠'
    if view=='top' and part=='trunk' and k=='v60':return '辅助图在车头误标尾门，数据无几何意义'
    if part=='trunk' and k in ('golf2','v60','ae86','supra','fd3s'):return '按掀背门外板统计，后玻璃及其密封件另计'
    if part=='hood' and k=='f40':return '前翻罩包含翼子板，辅助标注只覆盖中央一部分'
    if part=='headlight' and k in ('ae86','fd3s','nsx','f40'):return '闭灯姿态仅露固定灯组，升降灯需看夜间图'
    if part=='glass':return '玻璃取可见投影，胶条与镶边改变通光口边缘'
    if stats.get('p95_mm',0)>130:return '参考标签与实际件的区域差异较大，需结合原图及分色查看'
    return '两份投影的可见区域差'

def one(k,dst,ppm=256):
    car=shell.Car(k)
    image=np.asarray(Image.open('stage3/ref/v_'+k+'.png').convert('RGB'))
    if image.shape[:2]!=car.lab.shape:raise ValueError('参考分割与主图像素不一致')
    J,P=assemble.readback(k)
    data=ortho.packed(P)
    groups=np.array([ortho.category(key) for key in data[4]])
    dst=Path(dst)/'四视'
    dst.mkdir(exist_ok=True,parents=True)
    j=dict(id=k,ppm=ppm,raw_wheel_centers_m=list(map(float,car.wraw)),
           aligned_reference_m=list(map(float,car.wx)),model_wheel_centers_m=J['info']['wx'],views={})
    w=round(5.28*ppm);w+=w%2
    h=round(1.75*ppm);top=round(2.44*ppm)
    pad,gap,head,cap=38,22,124,54
    width=2*w+pad*2+gap
    board=Image.new('RGB',(width,head+2*h+top+cap*3+pad),'white')
    draw=ImageDraw.Draw(board)
    def label(x,y,text,size=27,color='#203043'):
        draw.text((x,y),text,font=font(size),fill=color)
    label(pad,17,k.upper()+'    /    原始参考与轮廓叠合',35)
    label(pad,74,'绿色为参考分割外缘',24,REF);label(pad+275,74,'红色为装配外缘',24,MODEL)
    label(pad+516,74,'按档案标定比例及轴距，含后视镜和尾翼',23)
    right=pad+w+gap
    label(right,17,'独立 GLB 装配    /    按零件分色',35)
    offset=right
    for key,title in [('Hood','机盖'),('Fender','前翼子板'),('Body','车顶与后侧围'),('Door','前门'),
                      ('DoorRear','后门'),('Trunk','尾盖'),('Glass','玻璃'),('Bumper','保险杠'),('LampR','尾灯')]:
        draw.rounded_rectangle((offset,78,offset+22,100),radius=4,fill=ortho.PALETTE[key])
        label(offset+32,74,title,22)
        offset+=len(title)*23+60
    for view in LABELS:
        plan=view=='top';end=view in ('front','rear')
        size=(w//2 if end else w,top if plan else h)
        center=(car.L/2,0,0 if plan else .74)
        rgb,lab,cal=reference(car,image,view,size,center,ppm)
        ids,n,d=ortho.render(data,view,size,center,ppm)
        colored=ortho.colored(data,ids,n)
        m1=silhouette(lab>0);m2=silhouette(ids>0)
        diff=compare(m1,m2,ppm)
        row=dict(silhouette=diff,reference_calibration=cal,parts={})
        if k=='ae86' and view=='top':
            _,old,prev=reference(car,image,view,size,center,ppm,legacy=True)
            row['alternate_calibration']=dict(reason='原标定排除 wing，误删参考中同色的后杠外沿',
                calibration=prev,silhouette=compare(silhouette(old>0),m2,ppm))
        # 仅在部件统计里排除镜壳和尾翼的遮挡。整车轮廓统计包含所有零件。
        hide=np.isin(lab,[shell.ID[t] for t in ('mirror','wing')]) | np.isin(ids,np.where(np.isin(groups,['Mirror','Spoiler']))[0])
        hide=nd.binary_dilation(hide,iterations=max(1,round(.008*ppm)))
        for part,match in COMPARE[view].items():
            ref=silhouette(lab==shell.ID[part],False)&~hide
            mod=silhouette(np.isin(ids,np.where(np.isin(groups,match))[0]),False)&~hide
            row['parts'][part]=compare(ref,mod,ppm)
            row['parts'][part]['interpretation']=interpretation(k,view,part,row['parts'][part])
        j['views'][view]=row
        rgb[nd.binary_dilation(outline(m1),iterations=2)]=REF
        rgb[nd.binary_dilation(outline(m2),iterations=1)]=MODEL
        x=pad+(w//2 if view=='rear' else 0)
        y=head+{'side':0,'top':h+cap,'front':h+top+2*cap,'rear':h+top+2*cap}[view]
        board.paste(Image.fromarray(rgb),(x,y))
        board.paste(colored,(x+w+gap,y))
        note='    含与鸭尾同色的后杠标注' if 'alternate_calibration' in row else ''
        label(x,y+size[1]+11,f"{LABELS[view]}    外缘差中位 {diff['median_mm']:.1f} mm    P95 {diff['p95_mm']:.1f} mm"+note,23)
        label(x+w+gap,y+size[1]+11,LABELS[view]+'    正交投影',23)
    board.save(dst/(k+'.jpg'),quality=95,subsampling=0)
    (dst/(k+'.json')).write_text(json.dumps(j,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(k,'外缘差 P95 mm',*[a['silhouette']['p95_mm'] for a in j['views'].values()],flush=True)
    return j

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('ids',nargs='*',default=list(shell.C))
    parser.add_argument('--out',default='stage3/验收')
    parser.add_argument('--ppm',type=int,default=256)
    args=parser.parse_args()
    for k in args.ids:one(k,args.out,args.ppm)
