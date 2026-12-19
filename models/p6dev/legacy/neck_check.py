"""Reproduce selected clearance bounds using the actual P6 assembly meshes. Read only."""
from pathlib import Path
import math, argparse, sys, json, numpy as np, heapq, fcl
from scipy.spatial.transform import Rotation
D=Path(__file__).resolve().parent
ap=argparse.ArgumentParser()
ap.add_argument('--root',type=Path,help='P6 folder containing simulation, geom and print')
opt=ap.parse_args()
root=opt.root.resolve() if opt.root else next(x for x in D.parents if (x/'simulation/balance.xml').is_file())
sys.path.insert(0,str(root/'geom'))
from cadcheck import Guard,sha
g=Guard(root/'simulation/balance.xml',exact=True)
m=json.loads((D/'build.json').read_text())
assert sha(root/'simulation/assets/body_R.stl')==m['output_asset_sha256']
assert sha(root/'print/body_R.stl')==m['output_print_sha256']
def pair(j,i,k,lo,hi,eps=.012,quick=False):
 a=g.axes[j];p=g.anchors[j]
 A=g.objects[i];B=g.objects[k]
 assert g.node[i]==g.parents[j] and g.node[k]==j+1
 A.setTransform(fcl.Transform(np.eye(3),np.zeros(3)))
 vv=[g.surf[n]-p for n in (i,k)]
 za,zb=[v@a for v in vv]
 axial=max(za.min()-zb.max(),zb.min()-za.max(),0.)
 rad=min(np.linalg.norm(np.cross(v,a),axis=1).max()for v in vv)
 target=0.7
 if quick and axial>target:return None
 dist=math.inf;at=None;probes=0
 left=np.deg2rad(lo);right=np.deg2rad(hi)
 def calc(t):
  nonlocal at,probes,dist
  R=Rotation.from_rotvec(t*a).as_matrix();x=p-R@p
  gap=(np.abs(g.mid[i]-x-R@g.mid[k])-g.half[i]-np.abs(R)@g.half[k]).max()
  if quick and gap>target+2*rad*np.sin(.25*(right-left))+1e-6:return gap
  B.setTransform(fcl.Transform(R,x))
  d=fcl.distance(A,B);probes+=1
  if d<=1e-6 and fcl.collide(A,B,fcl.CollisionRequest(),fcl.CollisionResult()):d=-1.
  if d<dist:dist=d;at=t
  return d
 calc(left);calc(right)
 todo=[]
 def push(l,r):
  t=(l+r)*.5
  d=calc(t)
  low=max(d-2*rad*np.sin(.25*(r-l))-1e-6,axial,0.)
  heapq.heappush(todo,(low,l,r))
 push(left,right)
 while todo and dist>0 and todo[0][0]<dist-eps and (not quick or todo[0][0]<target):
  lower,l,r=heapq.heappop(todo)
  t=(l+r)/2
  push(l,t); push(t,r)
  if probes>4000:break
 lower=todo[0][0]
 if quick and lower>=target:return None
 return dict(pair=[g.names[i],g.names[k]],lower_mm=lower,closest_mm=dist,angle_deg=np.rad2deg(at),probes=probes)

def check(j,item,l,r,tol):
 a,b=item['pair']
 result=pair(j,g.names.index(a),g.names.index(b),l,r,eps=tol)
 assert result['lower_mm']>0 and abs(result['closest_mm']-item['closest_mm'])<0.001
 print(a,b,l,r,'lower bound mm',round(result['lower_mm'],4))
for hi in (16,17):
 for d in json.loads((D/f'neck{hi}.json').read_text()):check(5,d,-55,hi,.001)
for d in json.loads((D/'candidate_limits.json').read_text()):
 check(g.joints.index(d['joint']),d['suggestion'],d['lo'],d['hi'],.002)
