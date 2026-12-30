"""同向重合面：copl3.py 数据目录 [前缀,前缀]。同一平面（0.3 cm、0.6°）、朝向相同、投影重叠、外观（材质+颜色）不同的三角。只看可见网格"""
import sys,time,numpy as np; from collections import Counter,defaultdict; sys.path[:0]=['stage3/scripts']; import citybin as cb
t0=time.time(); M=cb.read_mesh(sys.argv[1]+'/city_mesh.bin'); PF=tuple((sys.argv[2] if len(sys.argv)>2 else 'S_,W_,L_').split(',')); P=[];O=[];C=[];nm=[]
for k,m in M.items():
    if not k.startswith(PF) or k in('S_h','S_v') : continue
    for s in m.S: P.append(s[1][s[5]]); O.append(np.full(len(s[5]),len(nm))); C.append(s[4][s[5][:,0]].astype(np.int64)@[1,256,65536,16777216]); nm.append((k,s[0]))
P=np.concatenate(P).astype(float); O=np.concatenate(O); C=np.concatenate(C); mt=sorted({b for _,b in nm}); L=np.array([mt.index(b) for _,b in nm])[O]*(1<<33)+C
N=np.cross(P[:,1]-P[:,0],P[:,2]-P[:,0]); A=np.linalg.norm(N,axis=1); g=A>200; P,O,L,N,A=P[g],O[g],L[g],N[g]/A[g][:,None],A[g]/2; D=(N*P[:,0]).sum(1); lo,hi=P.min(1),P.max(1)
B=np.array([[1/3]*3,[.6,.2,.2],[.2,.6,.2],[.2,.2,.6]]); res=Counter(); ar=Counter(); ex={}; hit=np.zeros(len(P),bool)
grp=defaultdict(int)
for sh in(0,.5):
    K=np.c_[np.floor(N*50+sh),np.floor(D/.8+sh)].astype(np.int64); h=(K*np.array([73856093,19349663,83492791,2654435761])).sum(1); o=np.argsort(h,kind='stable'); hs=h[o]; st=np.r_[0,np.flatnonzero(np.diff(hs))+1,len(hs)]
    a,b=st[:-1],st[1:]; w=np.maximum.reduceat(L[o],a)!=np.minimum.reduceat(L[o],a)
    for x,y in zip(a[w],b[w]):
        j=o[x:y]; j=j[np.argsort(lo[j,0])]; l0=lo[j]; h0=hi[j]; en=np.searchsorted(l0[:,0],h0[:,0])
        for q in range(len(j)):
            r=np.arange(q+1,en[q])
            if not len(r): continue
            r=r[((l0[r]<h0[q]+.1)&(h0[r]>l0[q]-.1)).all(1)&(L[j[r]]!=L[j[q]])]
            for z in r:
                for s,t in((j[q],j[z]),(j[z],j[q])):
                    if hit[s] and hit[t]: continue
                    p=B@P[s]-P[t,0]; n=N[t]
                    if N[s]@n<.9999 or abs(p@n).max()>.3: continue
                    e1,e2=P[t,1]-P[t,0],P[t,2]-P[t,0]; f=2*A[t]; v=np.cross(p,e2)@n/f; u=np.cross(e1,p)@n/f
                    i=(v>.005)&(u>.005)&(v+u<.995)
                    if i.any() and not hit[s]:
                        hit[s]=True; fa=lambda i:(nm[O[i]][0].split('_')[0]+'_'+nm[O[i]][0].split('_')[1].rstrip('0123456789-'),nm[O[i]][1]); kk=(fa(s),fa(t)); res[kk]+=1; ar[kk]+=A[s]*i.mean()/1e4; ex.setdefault(kk,(nm[O[s]][0],nm[O[t]][0],(P[s].mean(0)/100).round(1).tolist()))
print('三角',len(P),'重合',int(hit.sum()),'用时 %.0fs'%(time.time()-t0))
for k,a in ar.most_common(40): print(round(a,2),'m2',res[k],*k,ex[k])
