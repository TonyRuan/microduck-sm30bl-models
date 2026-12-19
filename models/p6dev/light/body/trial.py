"""Export 6 mm strap reference for inert bench mock-up and check lateral misalignment.
Dimensions in mm. These are geometry envelopes only, not printable fasteners.
"""
from frame import *
import fcl
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(P/'P6C/P6/geom'))
from cadcheck import Guard,make
g=Guard(P/'P6C/P6/simulation/seat.xml')
mounts=('battery','electronics','rear_tray','tray_nuts','tray_bolts')
mov={k:make(v,f) for k,j,v,f in g.raw if k in mounts}
for k in ('pads','exit'):
 m=tm.load(P/f'P6B_FDM/battery/reference/{k}.stl')
 mov[k]=make(m.vertices,m.faces.astype(np.int32))
fix={k:make(v,f)for k,j,v,f in g.raw if k not in mounts and k not in ('body_L','body_R') and v[:,0].min()<-13 and v[:,2].max()>105 and v[:,2].min()<234}
def test(cy):
 b=tm.load(P/'P6B_FDM/battery/reference/bands.stl')
 y=b.vertices[:,1].copy()
 b.vertices[:,1]=np.sign(y)*(cy+(np.abs(y)-15.2)*6/9)
 if cy==16.7:b.export(D/'strap6_reference_only.stl')
 br=make(b.vertices,b.faces.astype(np.int32))
 def distance(v,w):return fcl.distance(v,w,fcl.DistanceRequest(),fcl.DistanceResult())
 stats={'center_abs_y_mm':cy,'static_gaps':{k:distance(br,v)for k,v in mov.items()},'trajectory_min_gaps_at_joint_zero':{}}
 for p in sorted(D.glob('pair_*.json')):
  a=json.loads(p.read_text())
  cg=np.array(a['cg_mm']);u=a['deflection_mm_rad']['guarded']
  rows=[]
  for t in np.linspace(0,1,11):
   r=Rotation.from_rotvec(np.array(u[3:])*t).as_matrix()
   x=t*np.array(u[:3])+cg-r@cg
   br.setTransform(fcl.Transform(r,x))
   rows+= [(distance(br,v),k,t)for k,v in fix.items()]
  stats['trajectory_min_gaps_at_joint_zero'][p.stem]=min(rows)
 return stats
out=[test(c) for c in (16.2,16.7,17.2)]
print(out)
(D/'trial.json').write_text(json.dumps(out,indent=2)+'\n')
