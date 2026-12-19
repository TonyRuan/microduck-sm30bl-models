"""Test for loss of support and ground approach of cut edges at every sampled pose.
Cached hulls are only used for min-z; oriented cut vertices are checked directly."""
from sync import *
from scipy.spatial import cKDTree,ConvexHull
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(S.parent/'geom'))
from cadcheck import Guard,load
def init():
 global g,parts
 g=Guard(S/'seat.xml');b=Guard(O/'seat.xml')
 parts={}
 for k in keys:
  i=g.names.index(k)
  v=np.unique(g.raw[i][2],axis=0)
  u=np.unique(b.raw[i][2],axis=0)
  new=v[cKDTree(u).query(v)[0]>.0002]
  assert len(new)>0
  parts[k]=(g.node[i],b.surf[i],g.surf[i],new[ConvexHull(new).vertices])
def one(path):
 a=load(path);R,t=g.fk(a)
 up=Rotation.from_quat(np.roll(a[:,3:7],-1,axis=1)).as_matrix()[:,2]
 local=np.einsum('bi,bnji->bnj',up,R.transpose(0,1,3,2))
 z=1000*a[:,2,None]+np.einsum('bi,bni->bn',up,t-g.origin)
 out={}
 for k,(i,b,v,c) in parts.items():
  def minz(m):
   return np.concatenate([(local[l:l+192,i]@m.T).min(1)for l in range(0,len(z),192)])+z[:,i]
  before=minz(b); now=minz(v);cut=minz(c)
  near=before<=.5
  out[k]=[float(now.min()),float(cut.min()),int(near.sum()),float(np.max(abs(now[near]-before[near]),initial=0))]
  if path.parent.name=='nominal_new':
   ref=read(path.with_name(path.stem+'_cad.json'))['ground_near']
   if k in ref:assert abs(now.min()-ref[k]['min_z_mm'])<1e-5
 return path.parent.name+'/'+path.stem,out
if __name__=='__main__':
 from multiprocessing import Pool
 jobs=[p for suite in sys.argv[1:] for p in sorted((D/'P6E_Sim/out'/suite).glob('*.npz'))]
 with Pool(3,initializer=init) as pool:data=dict(pool.imap(one,jobs))
 save(P/'checks'/('contact_'+sys.argv[1]+'.json'),dict(columns=['min_height_mm','min_cut_edge_height_mm','frames_old_at_0.5mm','max_support_change_at_0.5mm'],details=data))
 for k in keys:
  z=np.array([row[k] for row in data.values()]);print(k,len(z),z[:,:2].min(0),z[:,2].sum(),z[:,3].max())
