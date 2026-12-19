"""Existing strap path, varying width and y centre only. Does not model restraint capacity."""
from frame import *
from scipy.spatial.transform import Rotation
import fcl
sys.path.insert(0,str(P/'P6C/P6/geom'))
from cadcheck import make
ref=P/'P6B_FDM/battery/reference'
def obj(m):return make(m.vertices,m.faces.astype(np.int32))
trunk=obj(tm.load(P/'P6C/P6/simulation/assets/trunk.stl'))
tray=obj(tm.load(ref/'rear_tray.stl'))
bands=tm.load(ref/'bands.stl')
out={}
for width,cy in [(9,15.2),(8.,15.7),(7.,16.2),(6.,16.7),(5.,17.2)]:
 q=bands.copy()
 y=q.vertices[:,1].copy()
 q.vertices[:,1]=np.sign(y)*(cy+(np.abs(y)-15.2)*width/9)
 b=obj(q)
 row=dict(width_mm=width,center_y_mm=cy,gap_to_tray_mm=fcl.distance(b,tray,fcl.DistanceRequest(),fcl.DistanceResult()),checks={})
 for p in sorted(D.glob('pair_*.json')):
  a=json.loads(p.read_text())
  cg=np.array(a['cg_mm'])
  for style,u in a['deflection_mm_rad'].items():
   result=[]
   for t in np.linspace(0,1,21):
    r=Rotation.from_rotvec(np.array(u[3:])*t).as_matrix()
    x=t*np.array(u[:3])+cg-r@cg
    b.setTransform(fcl.Transform(r,x))
    d=fcl.distance(b,trunk,fcl.DistanceRequest(),fcl.DistanceResult())
    result.append(d)
   row['checks'][p.stem+style]=[result[0],min(result),result[-1]]
 print(width,cy,row)
 out[str(width)]=row
(D/'band.json').write_text(json.dumps(out,indent=2)+'\n')
