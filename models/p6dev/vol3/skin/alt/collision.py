"""Localize conflicts in the two left hip poses reported by the assembly sweep."""
from model import *
sys.path.insert(0,str(D.parents[1]))
import place as t
g=t.setup({'body_L':D/'cad/body_L.stl'})
i=g.names.index('body_L')
s=solid(tm.load(D/'cad/body_L.stl'));offset=g.raw[i][2].min(0)-np.array(s.bounding_box()[:3])
base=solid(orig('body_L'));old=solid(orig('body_L',G))
q=np.zeros((2,15));q[:,1]=np.deg2rad([15.25,22.]);q[:,2]=np.deg2rad(68.5)
R,T=g.fk(q)
c=[]
for a,b in [(0,'REF_SM30BL_case'),(0,'moving_hardware'),(1,'REF_SM30BL_shaft')]:
 j=g.names.index('left_knee/'+b)
 n,node,v,f=g.raw[j]
 vv=v@R[a,node].T+T[a,node]-offset
 h=solid(tm.Trimesh(vv,f));x=h^s
 c.append(dict(hardware=n,hip_roll_pitch_deg=np.rad2deg(q[a,1:3]),bbox=None if x.is_empty() else x.bounding_box(),volume_mm3=x.volume(),p6c_overlap_mm3=(base^h).volume(),p6g_overlap_mm3=(old^h).volume()))
save(D/'collision.json',c)
q=np.array([np.eye(15)[j]*a+np.eye(15)[j+1]*b for j in [0,1,3] for a in np.linspace(*g.lim[j],17)for b in np.linspace(*g.lim[j+1],17)])
z=t.motions(g,q);save(D/'coupled.json',z)
print(c,z['added'],flush=True)
