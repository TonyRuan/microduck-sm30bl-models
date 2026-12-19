"""Repeat the flat-ground walking and hopping audits against the 278-part P3 CAD."""
from cadcheck import Guard, D, sha, dump
import numpy as np
import argparse, time
def run(kind):
 g=Guard()
 cases=['nominal','hold','linear','weak_hold','weak_linear','repeated']
 if kind=='hop':cases=cases[1:]
 if kind=='walk':cases=cases[:1]
 out={}
 for key in cases:
  path=D.parent/('walk/trajectories'if key=='nominal'else'hop/results/raw')/(key+'.npz')
  with np.load(path,allow_pickle=False) as a:
   t=a['t'];x=a['qpos']
   dt=.020 if key=='nominal'else .001
   assert np.allclose(np.diff(t),dt)and len(t)==len(x)
   if kind=='walk':
    q=a['angles']
    assert np.array_equal(q[19::20],x[1:,7:])
    q=np.vstack((x[0,7:],q))
   elif kind=='hop':q=x
   else:q=x[::round(.02/dt)]
  st=time.time()
  d=g.audit(q)
  angles=np.rad2deg(q[:,-15:]);low,high=np.rad2deg(g.lim).T
  over=np.maximum(angles-high,low-angles)
  d['limit_crossings']={k:dict(frames=int((u>1e-6).sum()),peak_deg=u.max(),at_index=int(u.argmax()))for k,u in zip(g.joints,over.T)if u.max()>1e-6}
  d['source_sha256']=sha(path);d['source']=str(path.relative_to(D.parent));d['step_ms']=20 if kind=='20ms'else 1
  if q.shape[1]==22:
   z=g.clearance(q)
   i=np.array([k for k,n in enumerate(g.names)if n not in ('left_foot','right_foot')])
   a,b=np.unravel_index(np.argmin(z[:,i]),(len(z),len(i)))
   d['non_sole_min']=dict(frame=int(a),name=g.names[i[b]],mm=z[a,i[b]])
   d['both_feet_above_1mm']=int((z[:,[g.names.index(s+'_foot')for s in ('left','right')]].min(1)>1).sum())
  out[key]=d
  print(kind,key,d['count'],d['clashes'],round(d.get('min_ground_mm',0),3),d.get('non_sole_min'),d['limit_crossings'],round(time.time()-st,2),flush=True)
  dump(D/('track_'+kind+'.json'),out)
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('kind',nargs='?',default='20ms',choices=['20ms','walk','hop']);run(p.parse_args().kind)
