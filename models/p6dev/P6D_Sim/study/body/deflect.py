"""Screen rigid rear-rack displacements for body-fixed/neutral leg collisions.
Ignores body_L, body_R, which are flexible and intentionally contact the rack.
A collision invalidates the ideal free displacement beyond that point.
"""
from frame import *
import fcl
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(P/'P6C/P6/geom'))
from cadcheck import Guard,make
g=Guard(P/'P6C/P6/simulation/seat.xml')
mounts=('battery','electronics','rear_tray','tray_nuts','tray_bolts')
mov={k:make(v,f)for k,j,v,f in g.raw if k in mounts}
for k in ("bands","pads","exit"):
 m=tm.load(P/f"P6B_FDM/battery/reference/{k}.stl")
 mov[k]=make(m.vertices,m.faces.astype(np.int32))
m=tm.util.concatenate([tm.creation.box([.5,9,86.5]).apply_translation([-41.66,s*15.2,170.])for s in (1,-1)])
mov["strap_0.5_nominal"]=make(m.vertices,m.faces.astype(np.int32))
fix={k:make(v,f)for k,j,v,f in g.raw if k not in mounts and k not in ('body_L','body_R') and v[:,0].min()<-13 and v[:,2].max()>105 and v[:,2].min()<234}
out={}
for p in sorted(D.glob('pair_*.json')):
 a=json.loads(p.read_text())
 cg=np.array(a['cg_mm'])
 for style,u in a['deflection_mm_rad'].items():
  result=[]
  for t in np.arange(0,1.01,.1):
   r=Rotation.from_rotvec(np.array(u[3:])*t).as_matrix()
   x=t*np.array(u[:3])+cg-r@cg
   for v in mov.values():v.setTransform(fcl.Transform(r,x))
   pairs=[]
   for k,v in mov.items():
    for n,w in fix.items():
     req=fcl.DistanceRequest()
     d=fcl.distance(v,w,req,fcl.DistanceResult())
     pairs.append((d,k,n))
   print(p.stem,style,round(t,2), sorted(pairs)[:2],flush=True)
   result.append(dict(fraction=t,closest=sorted(pairs)[:8]))
  out[p.stem+style]=result
(D/'deflect.json').write_text(json.dumps(out,indent=2)+'\n')
