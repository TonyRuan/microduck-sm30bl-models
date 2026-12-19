"""Quantify the recorded P3 righting contacts. No dynamics or controls are changed."""
from pathlib import Path
import json,numpy as np,sys
import manifold3d as md,trimesh as tm
D=Path(__file__).resolve().parent
BASE=D.parent
if not (BASE/'simulation'/'balance.xml').exists():BASE=BASE.parent
sys.path.insert(0,str(BASE/'geom'))
from cadcheck import Guard,sha,dump
def inputs():
 g=Guard(BASE/'simulation'/'balance.xml')
 log=BASE/'recovery/motion_cad.json'
 snap=json.loads(log.read_text())
 for path,d in snap.items():
  f=BASE/'recovery'/path
  assert d['geometry_sha256']==g.sig and d['source_sha256']==sha(f)and d['stride']==1,(path,'CAD or trace mismatch')
  with np.load(f,allow_pickle=False)as arr:q=arr['qpos'][:,7:];u=arr['ctrl']
  assert len(q)==d['count']and np.isfinite(q).all()
  yield g,path,d,q,u
def ancestry(g,i):
 tree=set()
 while i:
  tree.add(i-1);i=g.parents[i-1]
 return tree
def measure():
 output={};cache={}
 for g,path,d,q,u in inputs():
  R,t=g.fk(q);pairs=[]
  data=dict(count=len(q),clashes=d['clashes'],dt_s=.001,geometry_sha256=g.sig,source_sha256=d['source_sha256'],pairs=pairs)
  output[path]=data
  for key,frames in d['hits'].items():
   names=key.split(' <> ');shapes=[];body=[]
   for n in names:
    _,i,v,f=g.raw[g.names.index(n)]
    if n not in cache:
     m=tm.Trimesh(v,f,process=True)
     M=md.Manifold(md.Mesh64(np.asarray(m.vertices,dtype=float),np.asarray(m.faces,dtype=np.uint64)))
     assert M.status()==md.Error.NoError and M.volume()>0,n
     cache[n]=M
    shapes.append(cache[n]);body.append(int(i))
   a,b=body;active=sorted(ancestry(g,a)^ancestry(g,b))
   volumes=[]
   for j in frames:
    rot=R[j,a].T@R[j,b];delta=R[j,a].T@(t[j,b]-t[j,a])
    Q=shapes[0]^shapes[1].transform(np.column_stack((rot,delta)))
    assert Q.status()==md.Error.NoError
    volumes.append(max(0.,Q.volume()))
   m=int(np.argmax(volumes));idx=frames[m]
   qdeg=np.rad2deg(q[idx]);udeg=np.rad2deg(u[idx]);lo,hi=np.rad2deg(g.lim).T
   def row(i):return dict(actual_deg=qdeg[i],target_deg=udeg[i],lower_deg=lo[i],upper_deg=hi[i],excess_deg=max(0.,qdeg[i]-hi[i],lo[i]-qdeg[i]))
   obj=dict(pair=key,count=len(frames),peak_index=idx,elapsed_s=(idx+1)*.001,max_mm3=volumes[m],affected_joints={g.joints[i]:row(i)for i in active},frame_volume_mm3=list(zip(frames,volumes)))
   pairs.append(obj);print(path,key,len(frames),idx,round(volumes[m],7),np.round(qdeg[active],2),flush=True)
   dump(D/'recovery_volume.json',output)
def clamp():
 out={}
 for g,path,d,q,u in inputs():
  angles=np.clip(q,g.lim[:,0],g.lim[:,1]);audit=g.audit(angles)
  out[path]=dict(source_sha256=d['source_sha256'],count=audit['count'],clashes=audit['clashes'],hits=audit['hits'])
  print(path,audit['clashes'],{k:len(v)for k,v in audit['hits'].items()},flush=True)
  dump(D/'recovery_clipped.json',out)

def restrict():
 clipped=json.loads((D/'recovery_clipped.json').read_text())
 results={}
 for g,path,d,q,u in inputs():
  if path!='back.npz':continue
  angles=np.clip(q,g.lim[:,0],g.lim[:,1])
  assert d['source_sha256']==clipped[path]['source_sha256']
  for v in [70.,65.,63.,60.,57.,55.,50.,45.,40.]:
   x=angles.copy();x[:,2]=np.minimum(x[:,2],np.radians(v));x[:,12]=np.maximum(x[:,12],-np.radians(v))
   ids=np.where((angles!=x).any(axis=1))[0]
   altered=g.audit(x[ids]);changed=set(ids)
   keys=set(clipped[path]['hits'])|set(altered['hits'])
   by_pair={k:sorted((set(clipped[path]['hits'].get(k,[]))-changed)|set(ids[altered['hits'].get(k,[])]))for k in sorted(keys)}
   count=len({i for a in by_pair.values()for i in a})
   results[str(v)]=dict(frames=len(q),changed=len(changed),remaining=count,by_pair={k:len(a)for k,a in by_pair.items()if a})
   print(v,len(ids),count,results[str(v)]['by_pair'],flush=True)
   dump(D/'recovery_hip_sensitivity.json',results)
if __name__=='__main__':
 if 'clip'in sys.argv:clamp()
 elif 'hip'in sys.argv:restrict()
 else:measure()
