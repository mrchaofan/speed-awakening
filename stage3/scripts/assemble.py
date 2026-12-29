"""组装预览数据：把一辆车的零件与轮子合成 npz，供 Blender 离线渲染核对。"""
import sys,pickle,json,re; sys.path.insert(0,"stage3/scripts"); import numpy as np; from wheels import *; from car_defs import C
SPEC=json.load(open("stage3/车型档案.json"))
def tyre(k,ax):
    m=re.search(r"(\d+)/",SPEC[k].get("tire_"+ax) or ""); w=int(m[1])/1000 if m else .225
    return dict(e46gtr=(.265,.295)).get(k,(w,w))[ax=="r"]
def rimratio(k,ax,R):
    """轮圈占轮胎半径的比例：按档案的轮圈英寸数算，含胎唇外沿 9 mm；档案缺数据时用 STOCK 的估计值"""
    r=str(SPEC[k].get("rim_"+ax) or "").replace("×","x"); m=re.search(r"x\s*(\d\d)",r) or re.search(r"(\d\d)\s*x",r) or re.search(r"R(\d\d)",str(SPEC[k].get("tire_"+ax) or ""))
    if not m: return STOCK[k][1]
    return min((int(next(g for g in m.groups() if g))*.0127+.009)/R,.80)
def poprot(L,pop,a=1.):
    """跳灯按铰链翻起：pop=(x,z,角度)，a 为开度"""
    hx,hz,d=pop; t=np.radians(d*a); C_,S_=np.cos(t),np.sin(t); r=lambda X,Z:(X*C_-Z*S_,X*S_+Z*C_); o=[]
    for m,V,N,U,F,c in L: x,z=r(V[:,0]-hx,V[:,2]-hz); a_,b_=r(N[:,0],N[:,2]); o.append((m,np.c_[x+hx,V[:,1],z+hz],np.c_[a_,N[:,1],b_],U,F,c))
    return o
def merge(L,T=lambda v:v,TN=lambda n:n,flip=False):
    o={}
    for m,V,N,U,F,c in L: o.setdefault(m,[]).append((T(V),TN(N),U,F[:,::-1] if flip else F,c))
    R=[]
    for m,q in o.items():
        n=0; Fs=[]
        for x in q: Fs.append(x[3]+n); n+=len(x[0])
        R.append((m,*[np.vstack([x[i] for x in q]) for i in(0,1,2)],np.vstack(Fs),np.vstack([x[4] for x in q])))
    return R
def track(k,ax,info):
    # 可靠轮距按档案取值。E46 采用四视图的赛用宽体版，档案的公路版未给轮距。
    data=SPEC[k]['variants']['alms_race'] if k=='e46gtr' else SPEC[k]
    mm=data.get("track_"+ax+"_mm")
    return mm*.0005 if mm else info["yW"][int(ax=="f")]-tyre(k,ax)/2-.012

def wheelset(k,info,sty=None):
    s,rr,col=STOCK[k]; col=tuple(x*.72 for x in col); s=sty or s; out=[]
    for a,ax in((1,"f"),(0,"r")):
        R=info["R"][a]; w=tyre(k,ax); rr=rimratio(k,ax,R); W=wheel(R,w,s,rr,col); D,Cal=brake(R*rr*.84,ax=="f",(.5,.03,.02) if k in("f40","e46gtr","evo9","p993") else (.55,.35,.02) if k in("r35","r34") else (.12,.12,.125),width=w,cover=bool(STY[s].get("cover"))); y=track(k,ax,info); out.append((R,w,y,W,D,Cal))
    return out
def offset(n,k=None):
    if n in ('FuelDoorL','FuelDoorR'):return (-.51,.87 if n.endswith('L') else -.87,1.08)
    if n=='FuelDoor':
        from panel_layout import FILLERS
        sign=FILLERS[k][-1] if k in FILLERS else -1.
        return (-.35,sign*.95,.87)
    if n=='PlateF':return (2.60,.19 if k=='evo9' else 0.,.09)
    if n=='WiperF':return (.69,.06,1.25)
    if n=='WiperR':return (-.92,0,1.34)
    if n=='Lip_cf':return (1.59,0,-.05)
    if n=='Skirt_cf':return (0,0,-.15)
    if n in ('Diff_cf','Diffuser'):return (-1.59,0,-.05)
    if n=='Exhaust':return (-.75,0,-.09)
    sign=1 if n.endswith('L') else -1
    if n.startswith(('Grille','Intake','Duct','Intercooler')):
        hand=sign if n.endswith(('L','R')) else 0.
        return (1.99,hand*.57,.46 if n.startswith('Grille') else -.02)
    if n.startswith('DoorR') and len(n)==6:return (-.25,sign*1.20,.15)
    if n.startswith('Door'):return (.11,sign*1.2,.15)
    if n.startswith(('Window','RearVent','FrontVent','Quarter')):return (0,sign*1.44,.82)
    if n.startswith('Mirror'):return (.32,sign*1.81,.56)
    if n.startswith('Skirt'):return (0,sign*.86,-.10)
    if n.startswith('Fender'):return (.48,sign*.82,.38)
    if n.startswith('Spoiler'):return (-.85,0,1.6)
    return {'Hood':(.34,0,1.35),'Trunk':(-.46,0,1.28),'Backglass':(-.55,0,1.63),
            'Glass':(.4,0,1.62),'Body':(0,0,.63),'Floor':(0,0,0),'BumperF':(1.25,0,.09),
            'BumperR':(-1.21,0,.09),'LampF':(.98,0,.83),'LampR':(-.92,0,.82),'Interior':(0,0,.11),
            'Engine':(.10,0,.39),'PopUp':(.64,0,.98),'FuelDoor':(-.35,.87,.87),'TailgateLamp':(-1.18,0,1.05),'Reflector':(-1.4,0,.48)}.get(n,(0,0,0))

def pose(J,parts,opened=0.,pop=0.,explode=0.,kit=False):
    from scipy.spatial.transform import Rotation
    spec={p['name']:p for p in J['parts']}
    out={}
    for n,p in spec.items():
        if p['optional'] and (not kit or n=='Spoiler_duck'):continue
        if kit and n in ('Spoiler','Diffuser'):continue
        M=np.eye(3);t=np.zeros(3)
        host=p; visited=set()
        while host:
            if host['name'] in visited:raise ValueError('循环父子连接')
            visited.add(host['name'])
            if host['axis']:
                a=pop if host['name']=='PopUp' else opened
                R=Rotation.from_rotvec(np.array(host['axis'])*np.deg2rad(host['open_deg']*a)).as_matrix()
                pivot=np.array(host['pivot'])
                M=np.einsum("ij,jk->ik",R,M)
                t=np.einsum('ij,j->i',R,t-pivot)+pivot
            host=spec[host['parent']] if host.get('parent') else None
        t+=np.array(offset(n,J['id']))*explode
        def rotate(v):return np.einsum('ij,kj->ik',v,M)
        out[n]=[(m,rotate(v)+t,rotate(nn),u,f,c) for m,v,nn,u,f,c in parts[n]]
    return out

def wheelparts(info,W,steer=0.,spin=0.,susp=0.,explode=0.):
    from scipy.spatial.transform import Rotation
    out={}
    for a,(radius,w,y,rim,disc,cal) in zip((1,0),W):
        for sign in (1,-1):
            origin=[info['wx'][a],sign*(y+explode*.66),radius+susp]
            pivot=Rotation.from_euler('z',steer if a else 0.,degrees=True)
            for name,L in (('Wheel',list(rim)+list(disc)),('Caliper',cal)):
                M=pivot if name=='Caliper' else pivot*Rotation.from_euler('y',spin,degrees=True)
                tag=name+('F' if a else 'R')+('L' if sign>0 else 'R')
                shift=np.array(origin)
                if name=='Caliper':shift[1]-=sign*explode*.32
                out[tag]=[(m,M.apply(v*[1,sign,1])+shift,M.apply(n*[1,sign,1]),u,f if sign>0 else f[:,::-1],c) for m,v,n,u,f,c in L]
    return out

def readback(k,**state):
    import modelize
    J,P,W=modelize.load(k)
    opts=dict(opened=0.,pop=0.,explode=0.,kit=False,steer=0.,spin=0.,susp=0.)
    opts.update(state)
    stock=pose(J,P,**{a:opts[a] for a in ('opened','pop','explode','kit')})
    stock.update(wheelparts(J['info'],W,**{a:opts[a] for a in ('steer','spin','susp','explode')}))
    return J,stock

def save(k,pieces,path):
    M=merge([x for L in pieces.values() for x in L])
    np.savez(path,names=np.array([m[0] for m in M]),**{f"{n}{i}":m[j+1] for i,m in enumerate(M) for j,n in enumerate("VNUFC")})
    print(k,len(pieces),sum(len(m[4]) for m in M),path)

if __name__=='__main__':
    import os
    for k in sys.argv[1:]:
        if k.startswith('--'):continue
        opts={x:float(os.getenv(var,'0')) for x,var in [('opened','OPEN'),('pop','POPA'),('explode','EXPLODE'),('spin','SPIN'),('steer','STEER'),('susp','SUSP')]}
        if '--raw' in sys.argv:
            info,parts=pickle.load(open(f"stage3/build/{k}.pkl","rb"))
            if 'PopUp' in parts:parts['PopUp']=poprot(parts['PopUp'],info['pop'],opts['pop'])
            parts={n:v for n,v in parts.items() if '_' not in n}
            parts.update(wheelparts(info,wheelset(k,info,os.getenv('STY'))))
        else:
            J,parts=readback(k,kit=bool(os.getenv('KIT')),**opts)
        save(k,parts,os.environ.get('ASM_FILE',f'/tmp/asm_{k}.npz'))
