"""glTF 2.0 二进制（.glb）读写。车坐标 (x 车头, y 左, z 上) ↔ glTF (X 左, Y 上, Z 前)。单位米。
读取端是通用的：在 Blender 里改过再导出的 .glb 也能直接用（支持节点变换、交错缓冲、各种索引/顶点色类型）。"""
import json,struct,numpy as np
LOOK=dict(CarBody=(.6,.6,.62,.3,.35),CarPart=(.1,.1,.11,0,.45),CarBlack=(.01,.01,.01,0,.75),CarGlass=(.05,.06,.07,0,.05),CarLens=(.8,.8,.8,0,.1),CarChrome=(.8,.8,.8,1,.1),CarLampH=(1,1,.95,0,.1),CarLampT=(.8,.05,.05,0,.12))
to=lambda a:np.asarray(a)[:,[1,2,0]]; fr=lambda a:np.asarray(a)[:,[2,0,1]]
def document(name,prims,pivot=(0,0,0),extras=None,preview=None):
    """prims: [(材质,V,N,UV,F,颜色)]，V 为整车坐标；写入时减去 pivot，节点平移为 pivot"""
    B=bytearray(); bv=[];ac=[];pm=[];mt=[]; D={}
    for m,V,N,U,F,C in prims: D.setdefault(m,[]).append((V,N,U,F,C))
    def put(a,t,comp,target,norm=False,mm=False):
        b=a.tobytes(); 
        while len(B)%4: B.append(0)
        bv.append(dict(buffer=0,byteOffset=len(B),byteLength=len(b),target=target)); B.extend(b); d=dict(bufferView=len(bv)-1,componentType=comp,count=a.shape[0] if t!="SCALAR" else a.size,type=t)
        if norm: d["normalized"]=True
        if mm: d["min"],d["max"]=[float(x) for x in a.min(0)],[float(x) for x in a.max(0)]
        ac.append(d); return len(ac)-1
    for m,L in D.items():
        o=0;Fs=[]
        for x in L: Fs.append(np.asarray(x[3])+o); o+=len(x[0])
        V,N,U,C=[np.vstack([np.asarray(x[i],np.float32) for x in L]) for i in(0,1,2,4)]; F=np.vstack(Fs).astype(np.uint32); u,inv=np.unique(F,return_inverse=True); V,N,U,C=V[u],N[u],U[u],C[u]; F=inv.reshape(-1,3).astype(np.uint32)
        N=N/np.maximum(np.linalg.norm(N,axis=1),1e-9)[:,None]
        # 平移到零件枢轴之后才得到最终存储精度。绝对坐标中仍有差别的窄边，
        # 可能在局部 float32 坐标下变成同一点。只删除实际塌缩的面并重排引用。
        local=V-np.asarray(pivot,np.float32)
        from mesh_integrity import vectors
        fn,area=vectors(local.astype(float),F)
        active=area>1.e-11
        if not active.all():
            used,remap=np.unique(F[active],return_inverse=True)
            if not len(used):raise ValueError(name+' '+m+' 坐标转换后为空')
            F=remap.reshape(-1,3).astype(np.uint32)
            local,N,U,C=local[used],N[used],U[used],C[used]
        at=dict(POSITION=put(to(local).astype("<f4"),"VEC3",5126,34962,mm=True),
                NORMAL=put(to(N).astype("<f4"),"VEC3",5126,34962),TEXCOORD_0=put(U.astype("<f4"),"VEC2",5126,34962))
        # 引擎顶点色 alpha 存灯罩亮度，标准 glTF 的 alpha 表示透光，不可混用。
        # 另存合法的自定义属性，标准查看器能单独看见灯罩，读回后恢复发光量。
        if m.split('.')[0] in ('CarLens','CarLensT'):
            at['_SA_GLOW']=put(C[:,3].copy().astype('<f4'),'SCALAR',5126,34962)
            C=C.copy();C[:,3]=1.
        if preview is not None:
            C=C.copy()
            C[:,3]=1.
        at['COLOR_0']=put((np.clip(C,0,1)*65535).round().astype('<u2'),'VEC4',5123,34962,True)
        r=LOOK.get(m.split("_")[0],(.5,.5,.5,0,.5))
        if m=='CarPart':
            r=(1.,1.,1.,float(np.clip(np.median(U[:,0]),0,1)),float(np.clip(np.median(C[:,3]),.09,1)))
        if m=='CarLens':r=(1.,1.,1.,.03,.095)
        a={'CarLens':.43,'CarGlass':.54}.get(m,1.)
        q=dict(name=m,pbrMetallicRoughness=dict(baseColorFactor=[*r[:3],a],metallicFactor=r[3],roughnessFactor=r[4]))
        if a<1.:q.update(alphaMode="BLEND",doubleSided=True)
        if m=='CarBody':q['extensions']={'KHR_materials_clearcoat':dict(clearcoatFactor=.82,clearcoatRoughnessFactor=.16)}
        if preview is not None:
            preview(q,m,U,C)
        mt.append(q)
        pm.append(dict(attributes=at,indices=put(F.ravel().astype("<u4"),"SCALAR",5125,34963),material=len(mt)-1))
    p=[float(x) for x in np.asarray(pivot,float)[[1,2,0]]]; J=dict(asset=dict(version="2.0",generator="chongqing_racing"),scene=0,scenes=[dict(nodes=[0])],nodes=[dict(name=name,mesh=0,translation=p,extras=extras or {})],meshes=[dict(name=name,primitives=pm)],materials=mt,accessors=ac,bufferViews=bv,buffers=[dict(byteLength=len(B))])
    if "CarBody" in D:J["extensionsUsed"]=["KHR_materials_clearcoat"]
    return J,B

def dump(path,J,B):
    while len(B)%4: B.append(0)
    J["buffers"][0]["byteLength"]=len(B); j=json.dumps(J,ensure_ascii=False).encode(); j+=b" "*(-len(j)%4)
    with open(path,"wb") as f: f.write(struct.pack("<4sII",b"glTF",2,28+len(j)+len(B))); f.write(struct.pack("<I4s",len(j),b"JSON")); f.write(j); f.write(struct.pack("<I4s",len(B),b"BIN\0")); f.write(B)

def write(path,name,prims,pivot=(0,0,0),extras=None):
    doc,data=document(name,prims,pivot,extras)
    dump(path,doc,data)
    # car.json 记录最终索引数，含局部坐标精度过滤。
    return sum(doc["accessors"][g["indices"]]["count"]//3 for g in doc["meshes"][0]["primitives"])

def read(path,grouped=False,overrides=None):
    """→ [(材质,V,N,UV,F,颜色)]，已还原到整车坐标"""
    b=open(path,"rb").read(); assert b[:4]==b"glTF",path; o=12; J=None; BIN=b""
    while o<len(b):
        n,t=struct.unpack_from("<I4s",b,o); d=b[o+8:o+8+n]; o+=8+n
        if t==b"JSON": J=json.loads(d)
        elif t==b"BIN\0": BIN=d
    T={5120:"i1",5121:"u1",5122:"<i2",5123:"<u2",5125:"<u4",5126:"<f4"}; K=dict(SCALAR=1,VEC2=2,VEC3=3,VEC4=4)
    def acc(i):
        a=J["accessors"][i]; v=J["bufferViews"][a["bufferView"]]; dt=np.dtype(T[a["componentType"]]); k=K[a["type"]]; s=v.get("byteStride",0) or dt.itemsize*k; off=v.get("byteOffset",0)+a.get("byteOffset",0); r=np.ndarray((a["count"],k),dt,BIN,off,(s,dt.itemsize)).copy(); return r/float(np.iinfo(dt).max) if a.get("normalized") else r
    out={} if grouped else []
    def mat(n):
        if "matrix" in n: return np.array(n["matrix"],float).reshape(4,4).T
        M=np.eye(4); x,y,z,w=n.get("rotation",[0,0,0,1]); M[:3,:3]=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])*np.array(n.get("scale",[1,1,1])); M[:3,3]=n.get("translation",[0,0,0]); return M
    def walk(i,M):
        n=J["nodes"][i]
        if overrides:n={**n,**overrides.get(n.get('name'),{})}
        M=np.einsum('ij,jk->ik',M,mat(n))
        if "mesh" in n:
            for p in J["meshes"][n["mesh"]]["primitives"]:
                a=p["attributes"]; V=np.einsum('ij,kj->ki',M[:3,:3],acc(a["POSITION"]).astype(float))+M[:3,3]; c=len(V); I=np.linalg.inv(M[:3,:3]); N=np.einsum('ij,jk->ik',acc(a["NORMAL"]).astype(float),I); N/=np.maximum(np.linalg.norm(N,axis=1),1e-9)[:,None]; U=acc(a["TEXCOORD_0"]).astype(float) if "TEXCOORD_0" in a else np.zeros((c,2)); C=acc(a["COLOR_0"]).astype(float) if "COLOR_0" in a else np.ones((c,4)); C=C if C.shape[1]==4 else np.c_[C,np.ones(c)]; F=acc(p["indices"]).astype(int).reshape(-1,3) if "indices" in p else np.arange(c).reshape(-1,3); F=F[:,::-1] if np.linalg.det(M[:3,:3])<0 else F; nm=J["materials"][p["material"]]["name"].split(".")[0] if "material" in p else "CarPart" 
                if '_SA_GLOW' in a:C[:,3]=acc(a['_SA_GLOW']).reshape(-1)
                target=out.setdefault(n['name'],[]) if grouped else out
                target.append((nm,fr(V),fr(N),U,F,C))
        for q in n.get("children",[]): walk(q,M)
    for r in J["scenes"][J.get("scene",0)]["nodes"]: walk(r,np.eye(4))
    return out
