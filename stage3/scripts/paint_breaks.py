"""双色漆与柱饰板分界。在已完成的同一块板上分配 PBR 材质，不产生第二道门缝。
仅在真实材质边界线性插值切分三角形，交点两侧共用同一位置和外板法向。
"""
import numpy as np
from shell import sst
from coach_shapes import TRIM

def distribute(item,D,col):
    m,v,n,u,f,c=item
    inside=D<0.
    mask=inside[f]
    def take(index,black):
        ids,faces=np.unique(index,return_inverse=True)
        return ('CarPart' if black else m,v[ids],n[ids],np.zeros_like(u[ids]) if black else u[ids],
                faces.reshape(-1,3),np.tile(col,(len(ids),1)) if black else c[ids])
    if not mask.any():return [item]
    if mask.all():return [take(f,True)]
    mixed=mask.any(1)&~mask.all(1)
    groups=[f[~mask.any(1)].tolist(),f[mask.all(1)].tolist()]
    if mixed.any():
        edges={}
        for tri in f[mixed]:
            pair=[[],[]]
            for a,b in zip(tri,np.roll(tri,-1)):
                left=int(inside[a]);right=int(inside[b])
                pair[left].append(a)
                if left!=right:
                    key=(min(a,b),max(a,b))
                    ix=edges.setdefault(key,len(v)+len(edges))
                    pair[left].append(ix);pair[right].append(ix)
            for g,q in zip(groups,pair):
                g.extend((q[0],q[i],q[i+1]) for i in range(1,len(q)-1))
        a,b=np.array(list(edges)).T
        t=(D[a]/(D[a]-D[b]))[:,None]
        def extend(at):
            return np.vstack([at,at[a]+(at[b]-at[a])*t]).astype(at.dtype)
        v,n,u,c=map(extend,(v,n,u,c))
        n/=np.maximum(1.e-9,np.linalg.norm(n,axis=1,keepdims=True))
    return [take(g,i) for i,g in enumerate(groups) if g]

def finish(c,layout,parts):
    for part,L in parts.items():
        if part!='Body' and not part.startswith(('Door','Fender','Skirt','Bumper')):continue
        out=[]
        for item in L:
            m,v,n,u,f,cc=item
            if m!='CarBody':
                out.append(item);continue
            x,y,z=v.T
            # 同色门框车型保留本体漆，只对参考明确的黑色 B 柱饰面分材质。
            if c.k=='ae86':
                line=.466+.012*sst(2.9,3.75,x)
                out.extend(distribute(item,z-line,(.017,.019,.024,.42)))
            elif part=='Body' and c.k=='nsx':
                # 黑色座舱围框从风挡下角一直收至中置舱盖，车顶和两侧 C 柱一体。
                height=.848-.087*sst(1.162,3.055,x)
                edge=np.maximum.reduce([height-z,.935-x,x-3.385])
                out.extend(distribute(item,edge,(.013,.015,.021,.195)))
            elif part.startswith('Skirt') and c.k=='r35':
                out.extend(distribute(item,z-.249,(.024,.026,.030,.36)))
            else:out.append(item)
        # 独立的黑色柱饰带与门框使用同一条 B 柱中心线。
        if c.k not in ('ae86','golf2','e30m3','nsx') and (part=='Body' or part.startswith('Door')) and layout.pillars:
            L=out;out=[]
            for item in L:
                m,v,n,u,f,cc=item
                if m!='CarBody':out.append(item);continue
                x,y,z=v.T
                za=layout.belt(x)
                edge=np.full_like(x,5.)
                for x0,x1,b in layout.pillars:
                    xp=.001*(x0+(x1-x0)*np.clip((z-za)/max(.15,c.H-c.zbelt-.06),0,1))
                    end=layout.rail.curve(np.clip(xp,layout.rail.lo,layout.rail.hi))
                    if c.k in ('p406','santana') and b>24:continue
                    edge=np.minimum(edge,np.maximum.reduce([np.abs(x-xp)-b*.001-.0025,za+.017-z,z-end-.003]))
                out.extend(distribute(item,edge,(.015,.017,.022,.25)))
        parts[part]=out
