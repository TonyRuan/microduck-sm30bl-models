"""Independent surface checks on the actual CAD via FCL. Excludes contacts inside each servo module."""
from base import *
from assemble15 import paths
from validate import init,add
import itertools,trimesh as tm
def cad(label):
 p=read(D/'scene'/(label+'.json')); d,x,b=(p[k]for k in ['d','x','b'])
 g,old=init();ws,ns=paths(d,x,b,p.get('boost',False))
 for j,k in enumerate(g.joint_names):g.centers[j]+=shift(k+'/',d,x,b)
 files={}
 if d or x:files.update({k:ws/(k+'.stl')for k in ['left_shin','right_shin']})
 if p['lip']:files.update({'skin/'+k:D/'chin/cad'/(k+'.stl')for k in ['head_L','head_R']})
 if b:files.update({k:ns/(k+'.stl')for k in ['neck_rear','neck_front']})
 if p['rail']:files['trunk']=F/'support/rails/trunk.stl'
 from audit import files as lightweight,parts
 with np.load(T/'cad_guard/triangles.npz')as arr:
  for i,k in enumerate(g.names):
   v=shift(k,d,x,b)
   if k not in files and not np.any(v):continue
   if k in files:M=tm.load(files[k])
   elif k.split('/')[-1]in lightweight:
    M=tm.load(lightweight[k.split('/')[-1]]).apply_transform(parts[k.replace('skin/','').replace('/','__')]['matrix'])
   else:M=tm.Trimesh(arr[f'v{i}'],arr[f'f{i}'],process=False)
   add(g,k,g.node[i],M.apply_translation(v))
 return g
def check(rows,g,ref=None):
 hits={};n=0;new=[];old=[]
 for j,q in enumerate(rows):
  t=g.contacts(q)
  if t:
   n+=1
   for a,b in t:hits.setdefault(a+' <> '+b,[]).append(j)
   if ref:
    if not ref.contacts(q):new.append(j)
    else:old.append(j)
 return dict(count=len(rows),clashes=n,additional=new,previous=old,hits=hits)
def arms(label):
 g=cad(label);ref=cad('stock')
 for u in [g,ref]:
  keep=(u.node>=6)&(u.node<=10);u.pairs=u.pairs[keep[u.pairs].any(axis=1)]
 t=read(T/'model/parameters.json')
 def q(a):return np.r_[0,0,-10,-20,4,a,0,0,10,20,-4]
 limits=[t['joints'][k]['joint_range_deg']for k in g.joint_names[5:10]]
 phases=[np.unique(np.r_[np.linspace(l,h,5),0])if i!=4 else np.array([0.,h])for i,(l,h)in enumerate(limits)]
 stages=dict(solo=[q(np.eye(5)[j]*v)for j,ab in enumerate(limits)for v in np.linspace(*ab,101)],corners=[q(np.array(a))for a in itertools.product(*phases)],grid=[q([n,h,0,0,l]) for n in (-10,)for h in np.arange(-55,56,2)for l in np.arange(0,31,2)])
 result={}
 for k,group in stages.items():
  result[k]=r=check(np.deg2rad(group),g,ref);print(label,k,r['count'],r['clashes'],len(r['additional']),flush=True)
 save(D/'data'/(label+'_limits.json'),result)
def verify(label):
 g=cad(label);result={}
 stages={'walk':np.load(D/'data'/(label+'.npz'))['qpos'][:,7:]}
 for k in ('squat','nod'):
  stages[k]=np.load(A/'model'/('full_'+k+'.npy'))[:201,7:]
 for suf in ['_support','_tip']:
  path=D/'data'/(label+suf+'.json')
  if path.exists():stages[suf]=np.array([a['pose'][7:]for a in read(path)if 'pose'in a])
 for k,group in stages.items():
  result[k]=r=check(group,g);print(label,k,r['count'],r['clashes'],list(r['hits'])[:4],flush=True)
 save(D/'data'/(label+'_fcl.json'),result)
if __name__=='__main__':
 for label in sys.argv[2:]:globals()[sys.argv[1]](label)
