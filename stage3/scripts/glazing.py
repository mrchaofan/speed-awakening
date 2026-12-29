"""整块玻璃与其包边一次生成。对相邻开口按车辆前后、左右和窗位表命名。
拆装归属由窗位表记录，不能对不同材质独立猜测车门归属。
"""
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from panel_mesh import pairs,flange,safe_shift

# 每侧由前往后，从参考确认的实体窗口。固定后侧窗并非所有车型都可打开。
SIDE={
    'e46gtr':('WindowF','Quarter'), 'r35':('WindowF','Quarter'),
    'r34':('WindowF','Quarter'), 'supra':('WindowF','Quarter'),
    'p406':('WindowF','WindowR','RearVent'), 'ae86':('WindowF','Quarter'),
    'p993':('FrontVent','WindowF','Quarter'), 'f40':('FrontVent','WindowF','Quarter'),
    'nsx':('WindowF',), 'fd3s':('WindowF',),
    'evo9':('WindowF','WindowR','RearVent'), 'e30m3':('WindowF','Quarter'),
    'golf2':('WindowF','Quarter'), 'santana':('FrontVent','WindowF','WindowR','Quarter'),
    'v60':('WindowF','WindowR','RearVent','Quarter')
}
HATCH={'ae86','supra','fd3s','golf2','v60','f40'}

def pane_map(k,V,F):
    a,b,_=pairs(V,F)
    count,comp=connected_components(coo_matrix((np.ones(len(a)),(a,b)),(len(F),)*2),directed=False)
    expected=2+len(SIDE[k])*2
    if count!=expected:
        raise ValueError(f'{k} 窗口数量异常：应有 {expected}，实际 {count}')
    side={'L':[],'R':[]}
    ends=[]
    for i in range(count):
        f=F[comp==i]
        p=V[np.unique(f)]
        mid=(p.min(0)+p.max(0))*.5
        if p[:,1].min()<0 and p[:,1].max()>0:ends.append((mid[0],f))
        else:side['L' if mid[1]>0 else 'R'].append((mid[0],f))
    if len(ends)!=2 or any(len(v)!=len(SIDE[k]) for v in side.values()):
        raise ValueError(f'{k} 左右窗数或中线跨越异常')
    ends.sort(key=lambda q:q[0])
    out={'Glass':ends[1][1],'Backglass':ends[0][1]}
    for hand,windows in side.items():
        for name,(_,f) in zip(SIDE[k],sorted(windows,key=lambda q:-q[0])):
            out[name+hand]=f
    return out

def parent(k,part):
    from front_intake import parent as intake_parent
    host=intake_parent(k,part)
    if host:return host
    if part.startswith(('WindowF','FrontVent','Mirror')):return 'Door'+part[-1]
    if part.startswith(('WindowR','RearVent')):return 'DoorR'+part[-1]
    if part=='WiperF':return 'Body'
    if part=='WiperR':return 'Trunk' if k in HATCH else 'Body'
    if part=='Backglass' and k in HATCH:return 'Trunk'
    if part.startswith('Spoiler') and k not in ('golf2',):return 'Trunk'
    if k=='f40':
        if part in ('LampF','PopUp'):return 'Hood'
        if part=='LampR' or part.startswith('FuelDoor'):return 'Trunk'
    if part=='TailgateLamp':return 'Trunk'
    if part in ('Reflector','Diffuser','Diff_cf'):return 'BumperR'
    if part=='Lip_cf':return 'BumperF'
    if part=='Exhaust':return 'Floor'
    return None

def glazing(c,emit,V,N,F):
    for part,f in pane_map(c.k,V,F).items():
        u,t=np.unique(f,return_inverse=True);t=t.reshape(-1,3)
        from door_trim import window_channel,FRAMED
        from panel_mesh import boundary,inset_patch
        mobile=part.startswith(('Window','FrontVent','RearVent'))
        frameless=mobile and c.k not in FRAMED and c.k!='v60'
        v,n=V[u],N[u]
        if frameless:
            # 无框玻璃边缘在窗洞内活动。按真实法截面让出角部压条和升降间隙。
            bnd=boundary(t,len(v))
            v,_=inset_patch(v,n,t,bnd,np.full(len(bnd),.0022))
        p=safe_shift(v,n,t,-n*(.0028 if frameless else .004))
        emit(part,'CarGlass',p,n,np.zeros((len(p),2)),t)
        if part in ('Glass','Backglass'):
            from wipers import pair
            pair(c,emit,part,p,n,t)
        window_channel(c,emit,part,v,n,t)
        def seal(_,mat,*args):emit(part,mat,*args)
        flange(seal,'Glass',v,n,t,None,frameless=frameless)
