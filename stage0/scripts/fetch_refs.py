"""卫星底图拼接（Esri World Imagery，仅作内部参考）与 Wikimedia Commons 照片索引。"""
import io, json, math, urllib.parse, urllib.request
from concurrent.futures import ThreadPoolExecutor
from PIL import Image
UA={"User-Agent":"map-research-script/0.1"}
def get(u): return urllib.request.urlopen(urllib.request.Request(u,headers=UA),timeout=25).read()
Z=17;n=2**Z
def t(lat,lon): return (lon+180)/360*n,(1-math.asinh(math.tan(math.radians(lat)))/math.pi)/2*n
x0,y0=map(int,t(29.5645,106.5165)); x1,y1=map(int,t(29.5470,106.5450))
T=[(x,y) for x in range(x0,x1+1) for y in range(y0,y1+1)]; im=Image.new("RGB",((x1-x0+1)*256,(y1-y0+1)*256)); bad=0
def tile(q):
    for _ in range(3):
        try: return q,Image.open(io.BytesIO(get(f"https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{Z}/{q[1]}/{q[0]}"))).convert("RGB")
        except Exception: pass
    return q,None
with ThreadPoolExecutor(4) as p:
    for (x,y),i in p.map(tile,T):
        if i is None: bad+=1
        else: im.paste(i,((x-x0)*256,(y-y0)*256))
im.save("stage0/reference/satellite_z17.jpg",quality=88); json.dump({"zoom":Z,"x0":x0,"y0":y0,"source":"Esri World Imagery"},open("stage0/reference/satellite_z17.json","w"))
print("卫星瓦片",len(T),"失败",bad,im.size)
out={}
for q in ("Liziba station","李子坝","Chongqing monorail Liziba building"):
    u="https://commons.wikimedia.org/w/api.php?"+urllib.parse.urlencode(dict(action="query",format="json",generator="search",gsrsearch=q,gsrnamespace=6,gsrlimit=30,prop="imageinfo",iiprop="url|extmetadata"))
    try:
        for p in json.loads(get(u)).get("query",{}).get("pages",{}).values():
            i=p["imageinfo"][0]; out[p["title"]]=(i["descriptionurl"],i["extmetadata"].get("LicenseShortName",{}).get("value"))
    except Exception as e: print(q,"失败",e)
json.dump(out,open("stage0/reference/commons_index.json","w"),ensure_ascii=False,indent=1)
for k,v in out.items(): print(k,"|",v[1],"|",v[0])
