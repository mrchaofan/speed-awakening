"""标线接缝检查：marks_check.py 数据目录 [贴图目录] [charts.pkl]。相邻两块路面在公共边上各取一次标线，两边不一致就是线断了或多出一截。列出长度与位置，一段超过 LIMIT 算一处，有就返回 1。"""
import sys,os,pickle; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import numpy as np, citybin as cb, road_marks as rm; from PIL import Image; from scipy.spatial import cKDTree; from scipy.sparse.csgraph import connected_components
LIMIT=.20   # 线宽 15 cm；线斜着压过接缝时，两块平滑结果差几厘米也会留下十来厘米的读数，肉眼连续。真断线（线整条错开或缺失）都在 0.24 m 以上
def main(D,tex="stage2/tex",ch="/tmp/sa/charts.pkl"):
    C=pickle.load(open(ch,"rb")); pg=np.stack([np.pad(a,((0,rm.PAGE-a.shape[0]),(0,rm.PAGE-a.shape[1]))) for a in(np.asarray(Image.open(f"{tex}/T_marks{i}.png")) for i in(0,1))]); m=np.array([c["m"] for c in C]); t=np.array([c["t"] for c in C]); q=np.array([c["pg"] for c in C])
    M=cb.read_mesh(D.rstrip("/")+"/city_mesh.bin"); T=[];K=[]
    for k,x in M.items():
        if k.startswith(("W_road","W_junction")):
            for s in x.S: T.append(s[1][s[5]].astype(float)); K.append(np.round(s[3][s[5][:,0],0]).astype(int)-rm.OFF)
    T,K=np.concatenate(T),np.concatenate(K); _,iv=np.unique(np.round(T*5).astype(np.int64).reshape(-1,3),axis=0,return_inverse=True); F=iv.reshape(-1,3); X=np.zeros((iv.max()+1,3)); X[iv.ravel()]=T.reshape(-1,3)
    E=np.sort(np.vstack([F[:,[0,1]],F[:,[1,2]],F[:,[2,0]]]),1); k=np.tile(K,3); o=np.lexsort((E[:,1],E[:,0])); E,k=E[o],k[o]; j=np.flatnonzero((E[1:]==E[:-1]).all(1)&(k[1:]!=k[:-1])); a,b=X[E[j,0]],X[E[j,1]]; n=np.maximum(np.ceil(np.linalg.norm(b-a,axis=1)/4),1).astype(int); r=np.repeat(np.arange(len(j)),n); u=(np.arange(len(r))-np.repeat(np.cumsum(n)-n,n)+.5)/n[r]; P=a[r]+(b-a)[r]*u[:,None]
    def val(c): p=np.einsum("nij,nj->ni",m[c],P[:,:2])+t[c]; p=np.clip(p-.5,0,rm.PAGE-2); i=p.astype(int); f=p-i; g=lambda x,y:pg[q[c],i[:,1]+y,i[:,0]+x].astype(float); return (g(0,0)*(1-f[:,0])+g(1,0)*f[:,0])*(1-f[:,1])+(g(0,1)*(1-f[:,0])+g(1,1)*f[:,0])*f[:,1]
    v=abs(val(k[j][r])-val(k[j+1][r]))>170; L=np.linalg.norm(b-a,axis=1)[r]/n[r]/100; Q=P[v]/100; c=connected_components(cKDTree(Q).sparse_distance_matrix(cKDTree(Q),.5))[1] if len(Q) else np.zeros(0,int); w=np.bincount(c,L[v]) if len(Q) else np.zeros(0); big=np.flatnonzero(w>LIMIT)
    print("块间接缝 %.0f m"%L.sum(),"标线两边不一致 %.2f m"%L[v].sum(),"超过 %.0f cm 的"%(LIMIT*100),len(big),"处",[(Q[c==i].mean(0).round(1).tolist(),round(w[i],2)) for i in big[np.argsort(-w[big])][:25]]); return len(big)
if __name__=="__main__": sys.exit(1 if main(*sys.argv[1:]) else 0)
