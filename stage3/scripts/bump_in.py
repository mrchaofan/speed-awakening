# 每条路按 3 m 一块，左右各留 0.45 m；路口铺面按 3 m 方格补
import pickle,numpy as np,struct,shapely
from scipy.interpolate import interp1d
d=pickle.load(open(__import__('os').path.dirname(__import__('os').path.abspath(__file__))+'/../data/roads.pkl','rb')); B=[]
for r,(l,rr,zl,zr) in enumerate(d['EDG']):
    n=len(l); c=d['RD'][r]['closed']; m=.45
    u=(rr-l)/np.linalg.norm(rr-l,axis=1)[:,None]; L=np.c_[l+u*m,zl]; R=np.c_[rr-u*m,zr]
    for i in range(n if c else n-1): j=(i+1)%n; B.append([r,*L[i],*R[i],*L[j],*R[j]])
nr=len(B)
def jz(J,p):
    from scipy.spatial import cKDTree
    t=cKDTree(J['pts'][:,:2]); dd,ii=t.query(p,k=min(60,len(J['pts']))); w=1/(dd+.03)**2.6; return (w*J['pts'][ii,2]).sum(1)/w.sum(1)
for k,J in enumerate(d['JN']):
    g=J['pg'].buffer(-.5)
    if g.is_empty: continue
    x0,y0,x1,y1=g.bounds
    for x in np.arange(x0,x1,2.):
        for y in np.arange(y0,y1,2.):
            q=shapely.box(x,y,x+2,y+2)
            if g.contains(q): p=np.array([[x,y+2],[x+2,y+2],[x,y],[x+2,y]]); z=jz(J,p); B.append([1000+k,*np.c_[p,z].ravel()])
B=np.array(B,'f4'); B[:,1:]*=np.tile([100,-100,100],4); open('/tmp/sa/bump.in','wb').write(struct.pack('<i',len(B))+B.astype('<f4').tobytes()); print(len(B),nr)
