"""Check moving complete ankle assemblies against all other stock CAD solid surfaces except shin, using relative transforms in mm."""
from scan import *
import os,itertools
lim=json.loads((R/'fit_42/training/model/parameters.json').read_text())['joints']
def groups(step):
 joints=list(lim);q=np.zeros(15)
 yield 'neutral',0,0,q
 for i in (0,1,2,3,4,10,11,12,13,14):
  lo,hi=lim[joints[i]]['joint_range_deg']
  for v in np.linspace(lo,hi,round((hi-lo)/step)+1):
   if not v:continue
   q=np.zeros(15);q[i]=np.radians(v)
   yield joints[i],i+1,v,q
def tracks(labels=('walk','squat','nod')):
 for tag in labels:
  if tag=='walk':a=np.load(R/'agile_hardware/forward/full.npz')['qpos'][:,7:]
  else:a=np.load(R/'agile_hardware/model'/('full_'+tag+'.npy'))[:201,7:]
  for j,q in enumerate(a):yield tag,-1,j,q
class Check:
 def __init__(s):
  g=s.g=guard()
  mark=s.mark=np.array([1 if n.startswith('left_ankle/') or n=='skin/left_foot' else 2 if n.startswith('right_ankle/') or n=='skin/right_foot' else 0 for n in g.names])
  # include same-link shifted pairs untouched by original CadGuard
  omit={'left_shin','right_shin','skin/camera_blank','skin/lamp_blank','skin/eye_ring'}
  pairs=np.array([(i,j)for i,u in enumerate(mark) if u>0 for j,v in enumerate(mark)if v<u and g.names[j]not in omit])
  anc=np.eye(16,dtype=bool)
  for i,p in enumerate(g.parents):anc[i+1]|=anc[p]
  sel=anc[g.node[pairs[:,0]]]^anc[g.node[pairs[:,1]]]
  s.pairs={i:pairs[sel[:,i]]for i in range(16)}
  s.pairs[0]=pairs;s.pairs[-1]=pairs;s.memo={}
 def run(s,variants,group,margin_mm=0.):
  g=s.g;n=len(variants)
  d,X=np.array(variants,dtype=float).T
  shift=np.zeros((n,3,3));shift[:,1,0]=shift[:,2,0]=X;shift[:,1,1]=-d;shift[:,2,1]=d
  totals=[{}for _ in variants]
  dist=[{}for _ in variants];req=g.fcl.DistanceRequest()
  counts={}
  for key,ix,val,q in group:
   counts[key]=counts.get(key,0)+1
   T=np.eye(3) + np.sin(q)[:,None,None]*g.skew + (1-np.cos(q))[:,None,None]*g.skew2
   M=g.centers-np.einsum('ijk,ik->ij',T,g.centers)
   rot=np.empty((16,3,3));rot[0]=np.eye(3)
   off=np.zeros((16,3))
   for i,par in enumerate(g.parents):
    rot[i+1]=rot[par]@T[i];off[i+1]=off[par]+rot[par]@M[i]
   rr=rot[g.node];pos=np.einsum('ijk,ik->ij',rr,g.mid)+off[g.node]
   ext=np.einsum('ijk,ik->ij',abs(rr),g.half)
   sh=np.einsum('ijk,n ik->nij',rot[[0,4,14]],shift)
   I,J=s.pairs[ix].T
   h=ext[I]+ext[J]+(margin_mm if margin_mm else -.0002)
   dx=pos[I]-pos[J]
   margin=np.max(abs(sh),axis=0)
   sel=np.where((abs(dx)<h+margin[s.mark[I]]+margin[s.mark[J]]).all(1))[0]
   if not len(sel):continue
   I=I[sel];J=J[sel]
   ss=sh[:,s.mark[I]]-sh[:,s.mark[J]]
   rows,cols=np.where((abs(dx[sel]+ss)<h[sel]).all(2))
   for a,b in zip(rows,cols):
    i,j=I[b],J[b]
    # both shapes to the coordinate frame of the fixed, unshifted original module
    R0=rr[j].T@rr[i];t0=rr[j].T@(off[g.node[i]]-off[g.node[j]]+ss[a,b])
    memo=(margin_mm,i,j,np.round(R0,10).tobytes(),np.round(t0,8).tobytes())
    if memo not in s.memo:
     g.objects[i].setTransform(g.fcl.Transform(R0,t0))
     g.objects[j].setTransform(g.fcl.Transform())
     s.memo[memo]=float(g.fcl.distance(g.objects[i],g.objects[j],req,g.fcl.DistanceResult())) if margin_mm else -int(g.fcl.collide(g.objects[i],g.objects[j],g.request,g.fcl.CollisionResult()))
    if margin_mm and s.memo[memo]<margin_mm:
     tag=g.names[i]+' & '+g.names[j]
     if tag not in dist[a] or s.memo[memo]<dist[a][tag][0]:dist[a][tag]=[float(s.memo[memo]),key,float(val)]
    if s.memo[memo]<0:
     tag=g.names[i]+' & '+g.names[j]
     totals[a].setdefault(key,{}).setdefault(tag,[]).append(float(val))
   if len(s.memo)>300000:s.memo.clear()
  return dict(samples=counts,scans=[dict(d_mm=v[0],ax_mm=v[1],hits=h,clearances=mm)for v,h,mm in zip(variants,totals,dist)])
if __name__=='__main__':
 a=Check()
 cases=list(itertools.product(range(0,21,2),range(-6,5,2)))
 for name,g in [('axis',groups(1)),('path',tracks())]:
  r=a.run(cases,g)
  (D/(name+'.json')).write_text(json.dumps(r,indent=1))
  print(r['samples'])
  for k in r['scans']:
   if k['hits']:print(k['d_mm'],k['ax_mm'],str({name:(min(v),max(v))for sub in k['hits'].values()for name,v in sub.items()})[:180])
