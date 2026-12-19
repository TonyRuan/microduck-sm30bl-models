"""Recompute adjacent-link geometric clearance across commanded physical joint ranges.
All distances mm. Adaptive bounds use closest distance at midpoint less maximum motion.
"""
from base import *
import math,itertools,time,heapq
from scipy.spatial.transform import Rotation
from cadcheck import stl
def setup():
 idx=g.names.index('body_R')
 v,f=stl(D/'assets/body_R.stl')
 g.objects[idx]=make(v,f)
 g.raw[idx]=('body_R',0,v,f)
 g.mid[idx]=(v.min(0)+v.max(0))*.5;g.half[idx]=np.ptp(v,axis=0)*.5
 g.surf[idx]=v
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
def group(j):
 lo,hi=np.rad2deg(g.lim[j])
 ids=[np.flatnonzero(g.node==x)for x in (g.parents[j],j+1)]
 pairs=[]
 for i,k in itertools.product(*ids):
  refs={g.names[n].split('/')[-1] for n in [i,k]}
  if refs=={'REF_MR105ZZ','REF_5x3p2x8_sleeve'}:continue
  result=pair(j,i,k,lo,hi,quick=True)
  if result is not None:pairs.append(result)
 pairs.sort(key=lambda x:x['lower_mm'])
 print(g.joints[j],len(pairs),pairs[:3],flush=True)
 return dict(axis=g.joints[j],lo=lo,hi=hi,pairs_checked=len(ids[0])*len(ids[1]),near=pairs)
def neck():
 ans={}
 for k in ['neck_pitch/rear_plugs','neck_pitch/F01_fixed_saddle']:
  for lim in [17.,17.5,18.]:
   z=pair(5,g.names.index('body_R'),g.names.index(k),-55,lim,eps=.001)
   ans[f'{k}_{lim}']=z;print(k,lim,z,flush=True)
 return ans
if __name__=='__main__':
 old=neck();setup();new=neck()
 dump(D/'plug.json',dict(old=old,new=new))
 groups=[]
 for j in range(5,10):
  groups.append(group(j))
  dump(D/'head_ranges.json',groups)
