"""用项目四视图标定和 Cycles 的正交相机参数裁切。仅做等比缩放和排版。"""
from pathlib import Path
import argparse,json
from PIL import Image, ImageDraw, ImageOps
from partcheck import font
ROOT=Path('stage3')
QA=ROOT/'验收'
SHOTS=ROOT/'shots'
OUT=QA/'对照'
BEFORE=OUT/'修前'
NAMES=dict(e46gtr='BMW M3 GTR · E46',e30m3='BMW M3 · E30',golf2='Golf II GTI',p406='Peugeot 406',santana='Santana',
           p993='Porsche 911 · 993',f40='Ferrari F40',nsx='Honda NSX',ae86='Toyota AE86',fd3s='Mazda RX-7 · FD3S',
           r34='Skyline GT-R · R34',r35='Nissan GT-R · R35',supra='Toyota Supra',evo9='Lancer Evolution IX',v60='Volvo V60')
INK='#12262f'
PAPER='#f4f5f2'
TEAL='#14665d'
def read(f):return json.loads(f.read_text())
def rgb(f):
    with Image.open(f) as im:return im.convert('RGB')
def fit(im,w,h,box=None):
    if box:im=im.crop(tuple(round(u*s) for u,s in zip(box,im.size*2)))
    return ImageOps.fit(im,(w,h),Image.Resampling.LANCZOS)
def shot(k,v):return rgb(SHOTS/k/(v+'.png'))
def capture(old,interim):
    BEFORE.mkdir(parents=True,exist_ok=True)
    for k in NAMES:
        src=old/k/'gray_front.png'
        if not (BEFORE/(k+'.jpg')).exists():
            rgb(src).save(BEFORE/(k+'.jpg'),quality=97,subsampling=0)
    for src,k in [(old/'e46gtr/gray_fq.png','e46gtr_fq'),(interim/'gray_fascia_q.png','p993_q'),(interim/'gray_fascia.png','p993_face')]:
        if not (BEFORE/(k+'.jpg')).exists():rgb(src).save(BEFORE/(k+'.jpg'),quality=97,subsampling=0)
def calibrated(k,w,h):
    cal=read(QA/'四视'/(k+'.json'))['views']['front']['reference_calibration']
    cx,cz=cal['origin']
    sx,sz=cal['px_per_m']
    ppm=w/2.08
    def sample(img,x0,z0,a,b):
        return img.transform((w,h),Image.Transform.AFFINE,(a/ppm,0,x0-.5*w*a/ppm,0,-b/ppm,z0+(.46+.5*h/ppm)*b),Image.Resampling.BICUBIC)
    yield sample(rgb(ROOT/'ref'/('v_'+k+'.png')),cx,cz,sx,sz)
    for im in (rgb(BEFORE/(k+'.jpg')),shot(k,'gray_front')):
        r=im.width/3.14
        yield sample(im,im.width/2,im.height/2+.76*r,r,-r)
def label(board,x,y,txt,size=26,col=INK):
    ImageDraw.Draw(board).text((x,y),txt,font=font(size),fill=col)
def overview(keys,index):
    w,h=656,290
    pad=34
    step=h+58
    W=w*3+2*pad+12
    def head(titles):
        sheet=Image.new('RGB',(W,118+step*len(keys)+23),PAPER)
        label(sheet,pad,16,titles[0],36)
        for i,txt in enumerate(titles[1:]):label(sheet,pad+i*(w+6),76,txt,24,TEAL)
        return sheet
    front=head(['前围对照   /   '+str(index+1).zfill(2),'项目四视图 · 正面','修正前 · 灰模','修正后 · 灰模'])
    whole=head(['灰模分件   /   '+str(index+1).zfill(2),'前侧','后侧','车身侧面'])
    for j,k in enumerate(keys):
        y=111+j*step
        for sheet in (front,whole):label(sheet,pad,y,NAMES[k],23)
        frames=list(calibrated(k,w,h))
        for i,(img,v) in enumerate(zip(frames,('fq','rq','side'))):
            x=pad+i*(w+6)
            front.paste(img,(x,y+39))
            whole.paste(fit(shot(k,'gray_'+v),w,h),(x,y+39))
        cell=Image.new('RGB',(w*3+12,h),PAPER)
        for i,im in enumerate(frames):cell.paste(im,(i*(w+6),0))
        cell.save(OUT/(k+'.jpg'),quality=95,subsampling=0)
    front.save(OUT/('前围_'+str(index+1)+'.jpg'),quality=95,subsampling=0)
    whole.save(SHOTS/('11_白模_'+'一二三'[index]+'.png'))
def detail(k):
    if k=='p993':
        old=rgb(BEFORE/'p993_q.jpg')
        views=[(im,(.13,.028,.922,.878)) for im in (old,shot(k,'gray_fascia_q'),shot(k,'day_fascia_q'))]
        headers=['01   修前 · 灯座凸起，挤压杠缝','02   灰模 · 灯圈下方留出翼板','03   材质 · 透镜、灯圈和前杠']
        lamp=read(QA/'灯座/p993.json')['lamp_seat']
        gap=min(v['rim_to_bumper_mm']['min'] for v in lamp.values())
        z=min(v['min_visible_fender_height_mm'] for v in lamp.values())
        note=f'左右共 70 个纵截面    /    灯圈与前杠最近采样距离 {gap:.1f} mm    /    灯下连续翼板最小净高 {z:.1f} mm'
        title='Porsche 911  ·  993     /     前翼子板与圆灯'
    else:
        box=(.045,.385,.363,.724)
        views=[(rgb(BEFORE/'e46gtr_fq.jpg'),box),(shot(k,'gray_fq'),box),(shot(k,'open_grille_open'),(.016,.014,.687,.706))]
        headers=['01   修前 · 上沿被切平，底部压缝','02   灰模 · 包边与内凹叶片','03   开盖 · 格栅随盖板抬升']
        ports=read(QA/'前围/e46gtr.json')['openings']
        n=ports['GrilleL']['vertical_blades_at_606']
        gap=min(ports['Grille'+s]['closest_to_bumper_mm'] for s in 'LR')
        note=f'每侧 {n} 片竖叶    /    机盖下缘连续    /    格栅与前杠最近采样距离 {gap:.1f} mm'
        title='BMW M3 GTR  ·  E46     /     机盖与双肾格栅'
    w,h=690,412
    board=Image.new('RGB',(3*w+84,h+201),PAPER)
    label(board,32,20,title,40)
    for i,((im,box),txt) in enumerate(zip(views,headers)):
        x=32+i*(w+10)
        label(board,x,89,txt,27,TEAL)
        board.paste(fit(im,w,h,box),(x,138))
    label(board,32,h+155,note,25)
    board.save(OUT/(k+'_局部.jpg'),quality=96,subsampling=0)
if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('--capture',nargs=2,type=Path,metavar=('PREVIOUS_SHOTS','INTERIM_993'))
    a.add_argument('--detail-only',action='store_true')
    args=a.parse_args()
    OUT.mkdir(exist_ok=True,parents=True)
    if args.capture:capture(*args.capture)
    for k in ['p993','e46gtr']:detail(k)
    if not args.detail_only:
        for i in range(3):overview(list(NAMES)[5*i:5*i+5],i)
