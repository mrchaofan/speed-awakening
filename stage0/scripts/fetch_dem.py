"""下载 Terrarium 高程瓦片并拼接；覆盖范围与路网查询一致。"""
import io, math, json, urllib.request
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from PIL import Image
Z=14; S,W,N,E=29.535,106.510,29.575,106.560
def xy(lat,lon):
    n=2**Z; return (lon+180)/360*n,(1-math.asinh(math.tan(math.radians(lat)))/math.pi)/2*n
x0,y0=map(int,xy(N,W)); x1,y1=map(int,xy(S,E))
def get(t):
    u=f"https://elevation-tiles-prod.s3.amazonaws.com/terrarium/{Z}/{t[0]}/{t[1]}.png"
    r=urllib.request.urlopen(u,timeout=30); a=np.asarray(Image.open(io.BytesIO(r.read())).convert("RGB")).astype(float)
    return t,a[...,0]*256+a[...,1]+a[...,2]/256-32768,r.headers.get("x-amz-meta-x-imagico-sources")
T=[(x,y) for y in range(y0,y1+1) for x in range(x0,x1+1)]
H=np.zeros(((y1-y0+1)*256,(x1-x0+1)*256)); src=set()
with ThreadPoolExecutor(4) as p:
    for (x,y),a,s in p.map(get,T):
        H[(y-y0)*256:(y-y0+1)*256,(x-x0)*256:(x-x0+1)*256]=a; src.add(s)
np.save("stage0/data/dem_z14.npy",H)
json.dump({"zoom":Z,"x0":x0,"y0":y0,"sources":sorted(map(str,src))},open("stage0/data/dem_z14.json","w"))
print("瓦片",len(T),"网格",H.shape,"来源",src,"高程范围",H.min(),H.max(),"分位",np.percentile(H,[1,10,50,90,99]))
