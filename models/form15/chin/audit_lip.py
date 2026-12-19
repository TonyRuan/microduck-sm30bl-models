from base import *
import sys,itertools
sys.path.insert(0,str(A));import audit
g=audit.CadGuard()
ids=[g.names.index('skin/'+k) for k in ('eye_ring','camera_blank','lamp_blank')]
for i,n in enumerate(g.names):
 if i in ids:continue
 k=n.split('/')[-1]
 if k in audit.files:
  q=n.replace('skin/','').replace('/','__')
  audit.replace(g,i,audit.files[k],np.array(parts[q]['matrix']))
i=ids[0];g.names[i]='lip';g.node[i]=g.joint_names.index('head_roll')+1
audit.replace(g,i,D/'cad/contact_only.stl',np.eye(4))
g.pairs=np.array([(i,j)for j in range(len(g.names)) if j not in ids and g.node[j]!=g.node[i]])
data=read(ROOT/'fit_42/training/model/parameters.json')['joints']
Q=np.array([data[k]['joint_range_deg']for k in g.joint_names]);phases=[]
for k in ('neck_pitch','head_pitch','head_yaw','head_roll','mouth'):
 a,b=Q[g.joint_names.index(k)];phases.append(np.unique(np.array([a,0,b]) if k=='mouth' else np.r_[np.linspace(a,b,5),0]))
report={}
for label,seq in [('walk',np.load(A/'forward/full.npz')['qpos'][:,7:]),('axes',np.radians([np.eye(15)[j]*v for j in range(5,10)for v in np.linspace(*Q[j],101)])),('corners',np.radians([np.r_[np.zeros(5),q,np.zeros(5)]for q in itertools.product(*phases)]))]:
 hits={}; collided=0
 for j,q in enumerate(seq):
  hs=g.contacts(q)
  if hs:collided+=1
  for a,b in hs:hits.setdefault(a+' & '+b,[]).append(j)
 report[label]=dict(count=len(seq),collided=collided,hits=hits)
 print(label,collided,flush=True)
(D/'stats/motion.json').write_text(json.dumps(report,indent=2))
