from inspectmesh import *
from itertools import product
sim=P/'alltop/P6G_Sim/P6'
sys.path.insert(0,str(sim/'geom'))
from cadcheck import make,fcl,Guard
from scipy.spatial import cKDTree
def run(tag):
 g=Guard(sim/'simulation/seat.xml')
 nms=['head_L','head_R']
 def new(s):return tr.load(D/tag/'cad'/f'{s}.stl')
 mm=[new(n)for n in nms];oo=[tr.load(sim/'simulation/assets'/f'{n}.stl')for n in nms]
 newobj=[make(m.vertices,m.faces)for m in mm]
 oldobj=[make(m.vertices,m.faces)for m in oo]
 qa=np.zeros(15);result={}
 for nd,res in [(9,0),(8,.1),(10,.2),(7,.5)]:
  ids=[i for i,j in enumerate(g.node)if j==nd and g.names[i]not in nms]
  axes=list(range(min(9,nd),max(9,nd)));sets=[]
  for j in axes:
   a,b=np.rad2deg(g.lim[j]);sets.append(np.linspace(a,b,round((b-a)/res)+1))
  samples=0;hits={}
  for ang in product(*sets):
   samples+=1;qa[axes]=np.deg2rad(ang)
   r,t=g.fk(qa);r=r[0];t=t[0]
   A=r[9].T@r[nd];v=r[9].T@(t[nd]-t[9])
   for ix in ids:
    o=g.objects[ix];o.setTransform(fcl.Transform(A,v))
    for i,model in enumerate(newobj):
     if fcl.collide(o,model,fcl.CollisionRequest(),fcl.CollisionResult()):
      hist=fcl.collide(o,oldobj[i],fcl.CollisionRequest(),fcl.CollisionResult())
      k=nms[i]+' vs '+g.names[ix]
      stat=hits.setdefault(k,dict(now=0,extra=0));stat['now']+=1;stat['extra']+=int(not hist)
  result[str(nd)]=dict(samples=samples,parts=len(ids),step=res,hits=hits)
  print(nd,samples,hits,flush=True)
 result['halves']=fcl.distance(*newobj,fcl.DistanceRequest(),fcl.DistanceResult())
 for i,s in enumerate('LR'):
  a=np.load(P/f'head_review/head_{s}.npz');v=a['v'][a['gap'].min(0)<=.5]
  err=tr.proximity.closest_point(mm[i],v)[1]
  result[s]=dict(n=len(v),max_error_mm=float(err.max()))
 print(result['halves'],result['L'],result['R'],flush=True)
 (D/tag/'sweep.json').write_text(json.dumps(result,indent=1))
if __name__=='__main__':run(sys.argv[1])
