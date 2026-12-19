"""Independent 3D isosurface, inserted into exact CAD. No projected holes."""
from links import *
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.ndimage import binary_fill_holes
import io
def isosurface(y,origin,dx,eps=.1):
 for lev in (0.,.000023,-.000017,.00017,-.0002,.00035):
  try:
   v,f,*_=marching_cubes(y,lev,allow_degenerate=False)
   m=tm.Trimesh(v.astype(float)*dx+origin,f,process=False)
   if m.volume<0:m.invert()
   s=solid(m).simplify(eps)
   if s.status()==md.Error.NoError:return s
  except Exception:continue
 raise ValueError('iso')
def clear_short(m,eps):
 i,j=m.edges_unique[m.edges_unique_length<eps].T
 n=len(m.vertices)
 count,ids=connected_components(coo_matrix((np.ones(len(i)),(i,j)),shape=(n,n)),directed=False)
 v=np.stack([np.bincount(ids,p)/np.bincount(ids)for p in m.vertices.T],axis=1)
 f=ids[m.faces];f=f[(np.diff(np.sort(f,axis=1),axis=1)>0).all(axis=1)]
 b=tm.Trimesh(v,f)
 assert b.is_volume and b.euler_number==m.euler_number
 return b
def pair(s,X):
 def readback(m):
  data=m.export(file_type='stl');a=tm.load(io.BytesIO(data),file_type='stl')
  if not a.is_volume or not a.is_watertight or a.body_count!=1 or a.euler_number!=m.euler_number or solid(a).genus()!=s.genus():raise ValueError(("stl",a.is_volume,a.body_count,a.is_watertight,a.euler_number,m.euler_number,s.genus(),a.volume))
  return a,data
 for e in [0.,.0004,.001,.003,.006,.012,.018,.03]:
  try:
   a=mesh(s.simplify(e)if e else s)
   if e:a=clear_short(a,.00022)
   m,dc=readback(a)
   orig=m.copy().apply_transform(np.linalg.inv(X));origin=orig.bounds[0].copy()
   orig.apply_translation(-origin)
   p,dp=readback(orig)
   T=X.copy();T[:3,3]+=X[:3,:3]@origin
   err=cKDTree(m.vertices).query(p.vertices@T[:3,:3].T+T[:3,3])[0].max()
   if err>.0005:continue
   return m,dc,dp,T,err,e
  except Exception as exc: print("geom",e,repr(exc),flush=True);continue
 raise RuntimeError('export')
def generate(k,tags):
 shell=k in ['L','R']
 if shell:
  import headstock as hs
  raw=hs.blank(k);actual=tm.load(FDM.parent/f'P6G_Sim/P6/simulation/assets/head_{k}.stl')
  X=hs.layout(k)[1]
  key='head_'+k
  extra=hs.blank(k,0)
 else:raw=stock(k);actual=prior(k);X=pose(k);key=k;extra=loadpart(k)
 st=solid(raw);ref=solid(actual)
 q=np.load(OUT/f'field{k}.npz')
 assert len(q['rho'])==51
 r=q['rho'][-1];v=q['xyz'];fix=q['fixed']
 h=1. if shell else read(OUT/f'trace{k}.json')['spec']['dx']
 origin=v.min(0)-h*6
 ii=np.rint((v-origin)/h).astype(int);shape=ii.max(0)+7
 ar=np.zeros(shape,'f');ar[tuple(ii.T)]=r
 dist,idx=edt(ar==0,return_indices=True)
 w=gaussian_filter(ar[tuple(idx)],.72)
 del idx
 # hard guard at clamps, slip planes, support patches and pins, no axis sharing
 prot=np.zeros(shape,bool);prot[tuple(ii[fix].T)]=True;d=edt(~prot)
 if shell:guard=hs.box([-35.5,2.5,373],[-4.5,28.5,427]) if k=='L' else md.Manifold()
 else:guard=ex.guards(k)
 for tag in tags:
  th=(tag%100)*.01
  z=w
  if k.startswith('neck') and tag>=100:
   outside=np.zeros(shape,bool);outside[tuple(ii.T)]=True
   depth=edt(outside)
   z=w - (.12 if tag<200 else .21)*np.clip(1.8-depth,0,1.36)
  val=np.minimum.reduce([th-z,(4.-dist)*.36,(d-1.22)*.34])
  lab,n=label(val>0);cnt=np.bincount(lab.ravel())
  val[(lab>0)&(cnt[lab]<15)]=-.03
  try:
   if val.max()>0:
    cutters=isosurface(val,origin,h,min(.055,.058*h))
    nw=st-(cutters-guard)
   else:nw=st
   non=sorted(nw.decompose(),key=lambda p:-p.volume())
   obj=non[0]
   # Filling a negative cavity is only allowed if the output stays in the authorized blank.
   shells=mesh(obj).split(only_watertight=False,repair=False)
   if len(shells)>1:
    obj=solid(max(shells,key=lambda z:z.volume))
   m,dc,dp,T,err,e=pair(obj,X)
   out=U/f't{tag}';(out/'cad').mkdir(exist_ok=True,parents=True)
   bb=solid(m);over=(bb-st).volume()
   if over>max(.65,0.0001*m.volume):print('excess',key,over,flush=True);continue
   (out/'cad'/f'{key}.stl').write_bytes(dc);(out/f'{key}.stl').write_bytes(dp)
   delta=(bb-ref).volume();ng=(bb-solid(extra)).volume()
   if not shell:loss=((st-bb)^guard).volume()
   else:loss=0
   rec=dict(before=actual.volume,domain=raw.volume,volume=m.volume,removed=(ref-bb).volume(),added=delta,grown=ng,over=over,guard_loss=loss,pruned=[x.volume()for x in non[1:]],threshold=th,genus=obj.genus(),ratio=m.volume/actual.volume,print_to_assembly=T,error=err,eps=e)
   if shell:
    c=np.load(P/f'head_review/head_{k}.npz');p=c['v'][c['gap'].min(0)<.5]
    rec.update(contact=len(p),max_contact_displacement=tm.proximity.closest_point(m,p)[1].max())
   save(out/f'{key}.json',rec)
   print(key,tag,round(rec['ratio'],4),int(delta),int(ng),'over',round(over,3),'guard',round(loss,4),'contact',rec.get('max_contact_displacement','-'),'genus',obj.genus(),flush=True)
  except Exception as e:print('failed',k,tag,repr(e),flush=True)
if __name__=='__main__':generate(sys.argv[1],list(map(int,sys.argv[2:])))
