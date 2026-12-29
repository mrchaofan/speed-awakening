"""分段并行下载 Copernicus GLO-30 中覆盖研究区的数据块，写入本地稀疏文件后裁剪。"""
import os, urllib.request
from concurrent.futures import ThreadPoolExecutor
import rasterio
from rasterio.windows import from_bounds
import sys
K="copernicus-dem-30m.s3.amazonaws.com/Copernicus_DSM_COG_10_N29_00_E106_00_DEM/Copernicus_DSM_COG_10_N29_00_E106_00_DEM.tif"
URL="https://"+K; TMP="stage0/data/cop30_sparse_win.tif"; B=tuple(map(float,sys.argv[1].split(",")))
def rng(a,b):
    for k in range(4):
        try:
            d=urllib.request.urlopen(urllib.request.Request(URL,headers={"Range":f"bytes={a}-{b}"}),timeout=45).read()
            if len(d)==b-a+1: return a,d
        except Exception as e: err=e
    raise RuntimeError(f"分段 {a}-{b} 下载失败")
with rasterio.Env(GDAL_DISABLE_READDIR_ON_OPEN="EMPTY_DIR"), rasterio.open("/vsicurl/"+URL) as s:
    w=from_bounds(*B,s.transform).round_offsets().round_lengths(); bh,bw=s.block_shapes[0]
    blocks=[(x,y) for y in range(w.row_off//bh,(w.row_off+w.height-1)//bh+1) for x in range(w.col_off//bw,(w.col_off+w.width-1)//bw+1)]
    seg=[(int(s.get_tag_item(f"BLOCK_OFFSET_{x}_{y}","TIFF",bidx=1)),int(s.get_tag_item(f"BLOCK_SIZE_{x}_{y}","TIFF",bidx=1))) for x,y in blocks]
size=int(urllib.request.urlopen(urllib.request.Request(URL,method="HEAD"),timeout=30).headers["Content-Length"])
parts=[(0,65535)]
for o,n in seg:
    st=n//8+1; parts+=[(o+i,min(o+i+st,o+n)-1) for i in range(0,n,st)]
with open(TMP,"wb") as f:
    f.truncate(size)
    with ThreadPoolExecutor(8) as p:
        for a,d in p.map(lambda q:rng(*q),parts): f.seek(a); f.write(d)
with rasterio.open(TMP) as s:
    a=s.read(1,window=w)
    with rasterio.open(sys.argv[2],"w",driver="GTiff",height=a.shape[0],width=a.shape[1],count=1,dtype=a.dtype,crs=s.crs,transform=s.window_transform(w)) as o: o.write(a,1)
os.remove(TMP)
print("数据块",blocks,"裁剪",a.shape,"高程",a.min(),a.max())
