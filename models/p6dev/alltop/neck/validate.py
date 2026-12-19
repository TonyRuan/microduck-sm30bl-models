from solver import *
from extract import path
from scipy.linalg import eigvalsh
import gc
def located_pose(k,f):
 rec=D/'datum.json'
 if rec.exists():
  d=read(rec).get(k,{})
  if d.get('sha256')==sha(f):return np.array(d['print_to_assembly'])
 return pose(k)
def stl_world(k,f):return tm.load(f).apply_transform(located_pose(k,f))
def analyze(k,f,dx):
 entry=D/'verify'/k/f'{f.parent.name}_{dx:.3f}.json';entry.parent.mkdir(exist_ok=True,parents=True)
 if entry.exists() and (a:=read(entry))['sha256']==sha(f):return a
 m=stl_world(k,f);s=System(k,m,dx)
 entry_data=dict(sha256=sha(f),dx_mm=dx,compliance=s.C.tolist(),source=f.parent.name,
                 volume_mm3=m.volume,analysis=s.spec)
 save(entry,entry_data);del s;gc.collect()
 return entry_data
def run(k,ts,dxs):
 out={}
 for dx in dxs:
  start=time.time()
  ref=analyze(k,PR/f'{k}.stl',dx);C=np.array(ref['compliance'])
  for t in ts:
   f=path(k,t)
   if not f.exists():continue
   cur=analyze(k,f,dx);c=np.array(cur['compliance'])
   r=C.diagonal()/c.diagonal();ev=eigvalsh(C,c)
   assert all(ref['analysis'][a]==cur['analysis'][a]for a in ['clamp_nodes','load_nodes'])
   print(k,dx,t,'V',round(cur['volume_mm3']/ref['volume_mm3'],4),'axis',round(min(r),4),'combo',round(min(ev),4),'omitted',cur['analysis']['omitted'],round(time.time()-start,1),'s',flush=True)
   out.setdefault(t,[]).append(dict(dx=dx,axis_ratio=r,combined_eigenvalues=ev,ref=ref,candidate=cur))
 return out
grids={'neck_front':[.69,.565],'neck_rear':[.69,.565],'head_carrier':[1.53,1.23],'head_pitch_yaw':[1.18,.93],'head_yaw_roll':[1.54,1.245]}
if __name__=='__main__':
 k=sys.argv[1]
 run(k,[float(q) if q[0] in "01."else q for q in sys.argv[3:]],grids[k][:int(sys.argv[2])])
