"""轮口、轮眉及轮罩共用同一圆弧和下方的直线过渡。
前轮额外预留舵角扫过胎肩的空间，数值与游戏 40 mm 降低套件配合。"""
import numpy as np

def offsets(k):
    front=dict(e46gtr=58,r35=57,f40=57,ae86=51,golf2=51,santana=51,p406=52,
               e30m3=53,p993=53,evo9=56).get(k,55)
    return [47 if k in ('e46gtr','r35','f40') else 45,front]

def radius(c,ax):
    cfg=c.coach if c.k=='v60' else c.design
    lip=cfg.get('wheel_lip',offsets(c.k))
    return c.R[ax]+(lip[ax] if isinstance(lip,(tuple,list)) else lip)*.001

def distance(c,ax,x,z):
    r=c.R[ax]
    # 沿下端延长 48 mm，轮口不随保险杠包角缩回轮胎内部。
    height=z-r
    d=np.hypot(x-c.wx[ax],height-np.clip(height,-.048,0))-radius(c,ax)
    if c.k=='e46gtr' and ax:
        # 低处的护板留出满舵与单侧下伸叠加时的胎肩余量。
        from shell import sst
        d-=.009*(1-sst(.106,.18,z))
    return d

# 视觉车轮相对车身的上压止点（mm，前、后），包含降低套件。
# 取在两侧满舵装车实测首次干涉之前，交付时用 assembly_check.py 再扫组装后的 GLB。
# 这是几何可用空间，不是悬架物理调校数据。
BUMP_MM = {
 'e46gtr':(58,48), 'r35':(52,41), 'r34':(58,52), 'p406':(52,58),
 'supra':(58,44), 'ae86':(58,65), 'p993':(65,48), 'e30m3':(58,58),
 'f40':(43,43), 'nsx':(58,48), 'fd3s':(52,58), 'evo9':(52,44),
 'golf2':(52,58), 'santana':(58,58), 'v60':(58,52),
}
