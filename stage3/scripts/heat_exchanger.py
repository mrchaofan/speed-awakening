"""从格栅看入的冷却组件。位于固定车架上，车辆设定只表示可见结构和布置。
进气后方的竖翅、横向扁管与封头沿导轨装配，避免把紧贴入口的深色平板当作风道。
"""
import numpy as np
from coach_shapes import casting,loft,TRIM,RUBBER

CORE=(.038,.042,.046,.53)
RIB=(.083,.088,.093,.398)
def tubes(x,cy,low,high,half):
    # 压扁管的横截面。两列焊接封头之间沿 Y 挤出。
    for z in np.linspace(low+.009,high-.009,max(4,round((high-low)/.014))):
        path=np.array([[-.003,-.0024],[.003,-.0024],[.0045,-.0011],
                       [.0045,.0011],[.003,.0024],[-.003,.0024]])
        yield loft([np.c_[x+path[:,0],np.full(len(path),cy+s*half),z+path[:,1]]
                    for s in (-1.,1.)],RIB,.37,cap=True)

def front_pack(c,emit):
    if c.k not in ('p993','nsx','f40'):return
    # 后置与中置车辆的前冷却件装在行李厢盆前方。
    # 993 的发动机为风冷，保留分置的前油冷及空调换热部件。
    if c.k=='p993':
        layouts=[(.178,s*.260,.194,.296,.153) for s in (-1.,1.)]
    else:
        layouts=[(.176,0.,.177,.306,.369)] if c.k=='f40' else [(.179,0.,.222,.377,.354)]
    for back,cy,lo,hi,w in layouts:
        x=c.L-back
        h=(hi+lo)*.5
        emit('Body',*casting([x-.012,cy,h],[.026,w*2,hi-lo],.006,CORE,.21,n=3))
        for part in tubes(x+.002,cy,lo,hi,w):emit('Body',*part)
        for side in (-1.,1.):
            emit('Body',*casting([x-.009,cy+side*w,h],[.041,.016,hi-lo+.012],.007,TRIM,.35,n=3))
            emit('Body',*casting([x-.077,cy+side*w,h],[.134,.013,.023],.004,RUBBER,.18,n=3))
