from sync import *
sys.path.insert(0,str(R/'P6/geom'))
from cadcheck import Guard,fcl
from scipy.spatial.transform import Rotation
def sweep(root):
 g=Guard(root/'seat.xml')
 cert=read(root.parent/'geom/seat_intervals.json')
 assert cert['sig']==g.sig
 records=[]
 for j,c in enumerate(cert['intervals']):
  for (a,b),ranges in c['uncertain']:
   parent,child=[g.objects[g.names.index(n)]for n in (a,b)]
   axis=g.axes[j];o=g.anchors[j];lo,hi=np.rad2deg(g.lim[j])
   qs=np.linspace(lo,hi,round((hi-lo)*10)+1)
   ds=[]
   for M in Rotation.from_rotvec(axis[None]*np.deg2rad(qs)[:,None]).as_matrix():
    child.setTransform(fcl.Transform(M,o-M@o))
    ds.append(fcl.distance(parent,child))
   child.setTransform(fcl.Transform())
   q=qs[np.array(ds)<0]
   records.append(dict(joint=g.joints[j],pair=[a,b],step=.1,mind=min(ds),colliding_count=len(q),first_last=[min(q),max(q)] if len(q)else [],nearest=qs[np.argmin(ds)]))
   if len(q) or min(ds)<.06:print(records[-1],flush=True)
 return records
if __name__=='__main__':
 for v,root in [('G',S),('F',O)]:
  save(D/f'sweep{v}.json',sweep(root))
