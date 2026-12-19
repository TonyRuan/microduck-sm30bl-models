from check import *
G=A/'p6dev/alltop/P6G_Sim/P6'
sys.path.insert(0,str(G/'geom'))
from cadcheck import Guard,make,stl,fcl,Rotation
g=Guard(G/'simulation/seat.xml')
def swept(side):
 f=make(*stl(D/f'added_{side}.stl'))
 log={}
 for i,(name,j,v,fac) in enumerate(g.raw):
  if name==f'head_{side}':continue
  if j not in [8,9,10]:continue
  obj=g.objects[i]
  if j==10:axis=9;angles=np.arange(0,30.01,.25)
  elif j==8:axis=8;angles=-np.arange(-8,11.01,.25)
  else:axis=8;angles=[0.]
  dist=[]
  for a in angles:
   p=g.anchors[axis];R=Rotation.from_rotvec(g.axes[axis]*np.deg2rad(a)).as_matrix()
   obj.setTransform(fcl.Transform(R,p-R@p))
   d=fcl.distance(f,obj,fcl.DistanceRequest(),fcl.DistanceResult())
   dist.append(d)
  log[name]=dict(min_gap_mm=float(min(dist)),at=float(angles[np.argmin(dist)])*(-1 if j==8 else 1),node=int(j),n=len(angles))
 return log
if __name__=='__main__':
 out={s:swept(s) for s in 'LR'}
 for side,z in out.items():print(side,sorted((r['min_gap_mm'],k,r['at']) for k,r in z.items())[:7])
 (D/'clearance.json').write_text(json.dumps(out,indent=2))
