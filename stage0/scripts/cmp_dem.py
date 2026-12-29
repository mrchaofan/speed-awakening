"""Copernicus(DSM) 与 SRTM 在关键点的交叉核对。"""
import json, urllib.request, rasterio
P={"李子坝站":(29.5556616,106.5339223),"佛图关站":(29.5520877,106.5277577),"鹅岭站":(29.5507912,106.5294874),"牛角沱站":(29.5634801,106.5388502)}
P.update({f"江面候选{i}":(29.5556616+y/110950,106.5339223+x/96840) for i,(x,y) in enumerate([(-600,50),(-300,200),(0,450),(150,650),(300,900)])})
u="https://api.opentopodata.org/v1/srtm30m?locations="+"|".join("%.6f,%.6f"%p for p in P.values())
R=json.load(urllib.request.urlopen(u,timeout=30))["results"]
with rasterio.open("stage0/data/cop30_crop.tif") as s:
    for (n,p),c,r in zip(P.items(),s.sample([(b,a) for a,b in P.values()]),R): print(n,"Copernicus %.1f"%c[0],"SRTM",r["elevation"])
