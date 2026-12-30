"""逐个物体验封闭：朝向一致的闭合曲面，对外部任意点的立体角之和恒为 0（T 形接缝不影响）。closed_check.py 数据目录 [前缀,前缀]"""
import sys,numpy as np; sys.path[:0]=['stage3/scripts']; import citybin as cb
PF=tuple((sys.argv[2] if len(sys.argv)>2 else 'S_,L_sail,L_station,L_beam,L_portal,W_wall,W_bridge,W_wing,W_side_,W_led,W_plaza,W_plinth,L_skybridge').split(',')); M=cb.read_mesh(sys.argv[1].rstrip('/')+'/city_mesh.bin'); B=[k for k in M if k.startswith(PF) and k not in('S_h','S_v')]; r=np.random.default_rng(1); bad=[]; tot=0; MAX=160
def om(T,p):
    a,b,c=[T[:,i]-p for i in range(3)]; la,lb,lc=[np.linalg.norm(x,axis=1) for x in(a,b,c)]; return 2*np.arctan2((a*np.cross(b,c)).sum(1),la*lb*lc+(a*b).sum(1)*lc+(b*c).sum(1)*la+(c*a).sum(1)*lb)
for k in B:
    T=np.vstack([s[1][s[5]] for s in M[k].S if s[0]!='StationSign'] or [np.zeros((0,3,3))]).astype(float)/100                       # StationSign：双面镂空字，本来就是一张片
    if not len(T): continue
    X=T.reshape(-1,3); c=X.mean(0); R=np.ptp(X,axis=0).max(); P=[c+d/np.linalg.norm(d)*R*1.1 for d in r.normal(size=(3,3))]
    q=np.unique(np.round(X*200).astype(np.int64),axis=0,return_inverse=True)[1].reshape(-1,3); E=np.vstack([q[:,[0,1]],q[:,[1,2]],q[:,[2,0]]]); n=q.max()+1; f=E[:,0]*n+E[:,1]; g=E[:,1]*n+E[:,0]; o=np.flatnonzero(~np.isin(f,g)&(E[:,0]!=E[:,1])); A=np.vstack([T[:,0],T[:,1],T[:,2]]); B_=np.vstack([T[:,1],T[:,2],T[:,0]]); L=np.linalg.norm(A[o]-B_[o],axis=1); o=o[L>.05]
    if len(o)>MAX: _,u=np.unique(np.floor((A[o]+B_[o])/2/1.5).astype(int),axis=0,return_index=True); o=o[u]; o=r.choice(o,MAX,False) if len(o)>MAX else o      # 对不上的边：每 1.5 m 取一条
    e=r.normal(size=(len(o),3)); m=(A[o]+B_[o])/2; P+=list(m+e/np.linalg.norm(e,axis=1)[:,None]*.1)          # 贴着对不上的边看：T 形接缝仍是整数，真开口明显不是整数（远处看小开口会漏判）
    d=[abs((lambda x:x-round(x))(om(T,p).sum()/(4*np.pi))) for p in P]; w=max(d); vol=np.einsum('ij,ij->i',T[:,0]-c,np.cross(T[:,1]-c,T[:,2]-c)).sum()/-6; tot+=len(P)
    if w>.01 or max(d[:3])>1e-4 or vol<0: h=np.array(P)[np.array(d)>.01]; bad.append((k,round(w,3),round(vol,1),len(h),h[:2].round(1).tolist()))
print('物体',len(B),'三角',sum(len(s[5]) for k in B for s in M[k].S),'取样点',tot,'不封闭或里外翻',len(bad),sorted(bad,key=lambda x:-x[1])[:20])
sys.exit(bool(bad))
