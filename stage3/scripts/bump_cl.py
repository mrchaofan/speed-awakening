import csv,sys,numpy as np,collections,re
from scipy.cluster.hierarchy import fcluster
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
import struct
f=sys.argv[1] if len(sys.argv)>1 else '/tmp/sa/bump.csv'
R=[r for r in csv.reader(open(f)) if r]; T=[r for r in R if r[0] in 'XY' ]
P=np.array([[float(r[2]),float(r[3]),float(r[4])] for r in T])/100; J=np.array([abs(float(r[5])) for r in T])
t=cKDTree(P); e=t.query_pairs(2.,output_type='ndarray'); n,l=connected_components(coo_matrix((np.ones(len(e)),(e[:,0],e[:,1])),(len(P),)*2),directed=False)
D='/Users/mi/Desktop/chongqing_racing/SpeedAwakening/Content/Data/'
RT=[]
for k in (1,3,7,9,10):
    b=open(D+f'route{k}.bin','rb').read(); A=np.frombuffer(b,'<f4',struct.unpack_from('<i',b,4)[0]*5,8).reshape(-1,5)[:,:3]/100; RT.append((k,cKDTree(A)))
g=lambda s:re.sub(r'(_c\d+)$','',s)
O=[]
for k in range(n):
    i=np.flatnonzero(l==k); c=P[i].mean(0); s=collections.Counter(g(T[a][6])+'>'+g(T[a][7]) for a in i); rd=collections.Counter(T[a][1] for a in i); near=[q for q,tt in RT if tt.query(P[i])[0].min()<4.5]
    O.append((J[i].max(),len(i),c.round(0),np.ptp(P[i],0).round(1),rd.most_common(3),near,s.most_common(3)))
O.sort(key=lambda x:-x[0]); print('团',n,'在路线上',sum(bool(o[5]) for o in O)); print('按最大台阶 1.2-2/2-5/5-15/15-60/60+',np.histogram([o[0] for o in O],[0,2,5,15,60,999])[0],'路线上',np.histogram([o[0] for o in O if o[5]],[0,2,5,15,60,999])[0])
for o in [o for o in O if o[0]>5][:int(sys.argv[2]) if len(sys.argv)>2 else 60]: print('%.1f 点%d'%o[:2],o[2],o[3],o[4],o[5],o[6])
