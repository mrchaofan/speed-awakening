"""公共函数：局部米制坐标（李子坝站为原点）、路网与高程采样。"""
import json, math
import numpy as np, rasterio
from scipy.ndimage import map_coordinates
LA0,LO0=29.5556616,106.5339223; KX=111320*math.cos(math.radians(LA0)); KY=110950; WATER=168.0
R={"motorway","trunk","primary","secondary","tertiary","residential","unclassified","service"}
def xy(lat,lon): return (lon-LO0)*KX,(lat-LA0)*KY
def ll(x,y): return LA0+y/KY,LO0+x/KX
with rasterio.open("stage0/data/cop30_crop.tif") as s: DEM=s.read(1).astype(float); INV=~s.transform
def z(x,y):
    la,lo=ll(np.asarray(x,float),np.asarray(y,float)); c,r=INV*(lo,la)
    return map_coordinates(DEM,[np.atleast_1d(r)-.5,np.atleast_1d(c)-.5],order=1,mode="nearest")
E=json.load(open("stage0/data/osm_raw.json"))["elements"]
ways={}
for e in E:
    t=e.get("tags",{}); h=t.get("highway","")
    if e["type"]=="way" and (h.replace("_link","") in R or t.get("railway")=="monorail"):
        ways[e["id"]]=dict(t=t,n=e["nodes"],p=np.array([xy(q["lat"],q["lon"]) for q in e["geometry"]]))
def resample(P,d=10):
    P=np.asarray(P,float); s=np.r_[0,np.cumsum(np.hypot(*np.diff(P,axis=0).T))]; q=np.linspace(0,s[-1],max(2,int(s[-1]/d)+1))
    return np.c_[np.interp(q,s,P[:,0]),np.interp(q,s,P[:,1])],q
