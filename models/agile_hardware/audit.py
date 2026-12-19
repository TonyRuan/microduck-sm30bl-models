from pathlib import Path
import sys,json,numpy as np
D=Path(__file__).resolve().parent;R=D.parent
sys.path.insert(0,str(R/'fit_42/training'))
from cad_guard import CadGuard
load=lambda p:json.loads(p.read_text())
files={k:D/g/'cad'/(k+'.stl') for g in ['head','frame','joint'] for k in load(D/g/'mass.json')}
files['face']=D/'model/face.stl'
parts={p['name']:p for p in load(R/'fit_42/assembly/parts.json')}
def replace(g,i,path,T):
 raw=path.read_bytes()
 points=np.frombuffer(raw,offset=84,dtype=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('attr','<u2')]))['v'].reshape(-1,3)
 vs,fs=np.unique(points,axis=0,return_inverse=True)
 vs=np.array(vs,dtype=float)@T[:3,:3].T+T[:3,3]
 faces=fs.reshape(-1,3).astype(np.int32)
 g.mid[i]=(vs.max(axis=0)+vs.min(axis=0))*.5;g.half[i]=np.ptp(vs,axis=0)*.5
 b=g.fcl.BVHModel();b.beginModel(len(vs),len(faces));b.addSubModel(vs,faces);b.endModel()
 g.objects[i]=g.fcl.CollisionObject(b)
def scan(label,fn=None):
 g=CadGuard()
 removed=set(load(D/'pod/pod_check.json')['removed']) if label=='pod' else {'skin/'+k for k in ('eye_ring','camera_blank','lamp_blank')}
 off=[i for i,name in enumerate(g.names) if name in removed]
 g.pairs=g.pairs[~np.isin(g.pairs,off).any(axis=1)]
 changed=0
 for i,name in enumerate(g.names):
  if i in off:continue
  k=name.split('/')[-1]
  if k in files:
   name=name.replace('skin/','').replace('/','__')
   replace(g,i,files[k],np.array(parts[name]['matrix']));changed+=1
 if label=='pod':
  for leaf in ['hood','face','bill','hardware']:
   i=off.pop()
   g.names[i]='pod_'+leaf;g.node[i]=6
   replace(g,i,D/'pod/cad'/('pod_'+leaf+'.stl'),np.eye(4))
   g.pairs=np.vstack([g.pairs,[[i,j] for j,name in enumerate(g.names) if g.node[j]!=6 and name not in removed]])
   changed+=1
 assert changed==(26 if label=="pod" else 37),changed
 result=dict(replaced=changed,pairs=len(g.pairs),trials={})
 stages={'walk':np.load(D/'forward'/(label+'.npz'))['qpos'][:,7:]}
 if fn:stages={'extra':np.load(fn)['qpos'][:,7:]}
 else:stages.update({k:np.load(D/'model'/(label+'_'+k+'.npy'))[:201,7:] for k in ['squat','nod']})
 for mode,Q in stages.items():
  if Q.shape[1]==11:Q=np.column_stack([Q[:,:6],np.zeros((len(Q),4)),Q[:,6:]])
  hits={}
  for j,q in enumerate(Q):
   for pair in g.contacts(q):hits.setdefault(' & '.join(pair),[]).append(j)
  print(label,mode,len(Q),len(hits),list(hits)[:3],flush=True)
  result['trials'][mode]=dict(samples=len(Q),hits=hits)
 (D/(label+('_extra' if fn else '')+'_guard.json')).write_text(json.dumps(result,indent=2))
if __name__=='__main__':scan(*sys.argv[1:])
