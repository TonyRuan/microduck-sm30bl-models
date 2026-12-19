from sync import *
sys.path.insert(0,str(R/'P6/geom'))
from cadcheck import Guard,fcl
from scipy.spatial.transform import Rotation
def scan(root):
 g=Guard(root/'seat.xml')
 cert=read(root.parent/'geom/seat_intervals.json');assert g.sig==cert['sig']
 out=[]
 for j,c in enumerate(cert['intervals']):
  for (a,b),ranges in c['uncertain']:
   parent,child=[g.objects[g.names.index(n)]for n in (a,b)]
   axis=g.axes[j];o=g.anchors[j];lo,hi=np.rad2deg(g.lim[j])
   qs=np.linspace(lo,hi,round((hi-lo)*10)+1)
   hits=[];contacts=[]
   for ang,M in zip(qs,Rotation.from_rotvec(axis[None]*np.deg2rad(qs)[:,None]).as_matrix()):
    child.setTransform(fcl.Transform(M,o-M@o))
    if fcl.collide(parent,child,fcl.CollisionRequest(),fcl.CollisionResult()):hits.append(ang)
   child.setTransform(fcl.Transform())
   out.append(dict(joint=g.joints[j],pair=[a,b],step=.1,range=[lo,hi],count=len(qs),hits=hits))
   if hits:print(a,b,len(hits),min(hits),max(hits),flush=True)
 return out
if __name__=='__main__':
 for label,root in [('G',S),('F',O)]:
  save(D/f'range{label}.json',scan(root))
