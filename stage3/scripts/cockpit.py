"""驾驶舱视角的眼点：从导出的内饰网格里按连通块找方向盘（直径约 37 cm 的倾斜圆环），再按座椅位置与车顶净空定眼睛。写 Content/Data/cockpit.txt（车型 x y z，厘米，车坐标）。"""
import sys,os,json; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import numpy as np
from citybin import read_mesh
from scipy.sparse import coo_matrix; from scipy.sparse.csgraph import connected_components
def wheel(I):
    for m,V,N,U,C,F in I.S:
        if m!='CarPart': continue
        _,q=np.unique(V.round(2),axis=0,return_inverse=True); q=q.ravel(); f=q[F]; n=q.max()+1; e=np.vstack([f[:,:2],f[:,1:]]); l=connected_components(coo_matrix((np.ones(len(e)),(e[:,0],e[:,1])),(n,n)),directed=False)[1][q]
        for k in np.unique(l):
            v=V[l==k]; d=np.ptp(v,axis=0)
            if 33<d[1]<41 and 30<d[2]<39 and 10<d[0]<22: return (v.min(0)+v.max(0))/2
RT=os.path.join(os.path.dirname(os.path.abspath(__file__)),'../../'); D=RT+'SpeedAwakening/Content/Data/'; o=['# 由 stage3/scripts/cockpit.py 生成：车型 眼点 x y z（厘米，车坐标）']
for c in json.load(open(D+'cars.json')):
    k=c['id']; M=read_mesh(RT+f'stage3/export/{k}.bin'); I=M[f'K_{k}_Interior']; w=wheel(I)   # 方向盘中心
    A=np.vstack([s[1] for s in I.S]); y=w[1]; seat=A[(np.abs(A[:,1]-y)<14)&(A[:,0]<w[0]-45)&(A[:,0]>w[0]-110)]; top=seat[:,2].max(); hx=seat[seat[:,2]>top-6][:,0].max()   # 头枕前缘
    B=M[f'K_{k}_Body'].tri(); m=B.mean(1); r=m[(np.abs(m[:,1]-y)<14)&(np.abs(m[:,0]-(w[0]-45))<18)&(m[:,2]>top-10)]; roof=r[:,2].min() if len(r) else top+22
    e=np.array([max(hx+16,w[0]-58),y,min(w[2]+30,roof-9)]); o.append(f'{k} '+' '.join(f'{v:.1f}' for v in e)); print(k,'轮',w.round(),'枕前',round(hx),'枕顶',round(top),'顶',round(roof),'眼',e.round())
open(D+'cockpit.txt','w').write('\n'.join(o)+'\n')
