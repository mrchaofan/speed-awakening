"""从卫星图提取屋顶矩形与林地（局部米制坐标）→ stage2/data/survey.npz；另输出核对图。"""
import sys,math,json,numpy as np; sys.path.insert(0,"stage0/scripts")
from geo import LA0,LO0,xy,z,WATER
from PIL import Image,ImageDraw
from scipy import ndimage as nd
from shapely.geometry import MultiPoint,Polygon,Point
im=np.asarray(Image.open("stage0/reference/satellite_z17.jpg").convert("RGB")).astype(float); H,W,_=im.shape
n=2**17; px0=((LO0+180)/360*n-104317)*256; py0=((1-math.asinh(math.tan(math.radians(LA0)))/math.pi)/2*n-54259)*256; M=156543.034*math.cos(math.radians(LA0))/n
def to(px,py): return (np.asarray(px)-px0)*M,(py0-np.asarray(py))*M
R,G,B=im.transpose(2,0,1); L=im.mean(2); S=im.max(2)-im.min(2); gs=lambda a,s:nd.gaussian_filter(a,s)
water=nd.binary_opening((abs(gs(R,3)-150)<40)&(gs(R,3)-gs(B,3)>32)&(nd.generic_gradient_magnitude(gs(L,2),nd.sobel)<14),iterations=6)
lab,k=nd.label(water); sz=nd.sum(water,lab,range(1,k+1)); water=np.isin(lab,1+np.where(sz>40000)[0]); water=nd.binary_dilation(water,iterations=4)
green=(gs(G,1.5)-gs(R,1.5)>-2)&(gs(G,1.5)-gs(B,1.5)>6)&(gs(L,2)<125)&~water
forest=gs(green.astype(float),4)
roof=(gs(L,.8)>150)&(S<48)&~water
roof=nd.binary_opening(nd.binary_closing(roof,iterations=1),iterations=2); lab,k=nd.label(roof); out=[]
for i,sl in enumerate(nd.find_objects(lab),1):
    yy,xx=np.nonzero(lab[sl]==i); a=len(yy)*M*M
    if a<70 or a>4500: continue
    X,Y=to(xx+sl[1].start,yy+sl[0].start); q=MultiPoint(np.c_[X,Y]).minimum_rotated_rectangle
    if q.geom_type!="Polygon": continue
    c=np.array(q.exterior.coords)[:4]; u,v=c[1]-c[0],c[2]-c[1]; l1,l2=np.hypot(*u),np.hypot(*v)
    if min(l1,l2)<7 or max(l1,l2)/min(l1,l2)>7 or a/(l1*l2)<.42: continue
    m=c.mean(0); out.append((*m,l1+1.5,l2+1.5,math.atan2(u[1],u[0]),a))
out=np.array(out); print("屋顶",len(out),"林地占比 %.2f"%(forest>.5).mean(),"水面占比 %.2f"%water.mean(),"米/像素 %.3f"%M)
np.savez_compressed("stage2/data/survey.npz",roofs=out,forest=(forest*255).astype(np.uint8),water=water,px0=px0,py0=py0,M=M)
V=Image.fromarray(im.astype(np.uint8)); ov=np.asarray(V).copy(); ov[forest>.5]=ov[forest>.5]*.6+np.array([0,90,0])*.4; ov[water]=ov[water]*.6+np.array([0,60,160])*.4
V=Image.fromarray(ov.astype(np.uint8)); D=ImageDraw.Draw(V)
for x,y,a,b,t,_ in out:
    c=[(x+math.cos(t)*a/2*i-math.sin(t)*b/2*j,y+math.sin(t)*a/2*i+math.cos(t)*b/2*j) for i,j in((1,1),(1,-1),(-1,-1),(-1,1))]; D.polygon([(p/M+px0,py0-q/M) for p,q in c],outline=(255,0,0))
f=np.load("stage1/data/flagship.npz")["P"]; D.line([(p/M+px0,py0-q/M) for p,q in f],fill=(255,220,0),width=3)
V.crop((900,250,2500,1650)).save("/tmp/survey.jpg",quality=85)
