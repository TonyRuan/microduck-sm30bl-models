"""3-D isodensity extraction against exact functional blank. No planar sketch."""
from optimize import *
import scipy.ndimage as nd
from skimage.measure import marching_cubes
from extract import asstl,clean
from report import hardware
def largest(o):return max(o.decompose(),key=lambda b:b.volume())
@lru_cache(None)
def field(k):
 d=np.load(here/f'data/{k}.npz');a=d['active'];dx=float(d['dx']);n=5
 vol=np.full(d['dims']+2*n,-1.,np.float32);q=np.ones(len(a),np.float32)
 q[a]=d['density'][-1]
 if k=='trunk':q[a]=d['density'][-4:].mean(axis=0)
 vol[tuple((d['inds']+n).T)]=q
 # Interpolate the nearest material density a few cells into the void.
 dist,ids=nd.distance_transform_edt(vol<0,return_indices=True)
 local=vol[tuple(ids)];local[dist>3.2]=1.
 arr=nd.gaussian_filter(local,.50)
 arr[vol==1.]=1.
 # Do not promote an isolated speck to a cutter.
 start=d['origin']+(.5-n)*dx
 return arr,dx,start
@lru_cache(None)
def raw(k):return solid(tm.Trimesh(**np.load(here/"data/trunk_clean.npz"))) if k=="trunk" else solid(blank(k))
def cutter(k,t):
 arr,dx,start=field(k)
 v,f,*_=marching_cubes(arr,t,allow_degenerate=False,spacing=(dx,)*3)
 m=tm.Trimesh(v+start,f)
 if m.volume<0:m.invert()
 neg=solid(m).simplify(.080)
 # Drop closed internal bubbles in the extractor. A retained low-density island must exit to air.
 cuts=[]
 for h in neg.decompose():
  if h.volume()<=38: continue
  slicevol=(h^raw(k)).volume()
  if slicevol<34 or h.volume()-slicevol<32: continue
  cuts.append(h)
 if not cuts:return md.Manifold()
 return md.Manifold.batch_boolean(cuts,md.OpType.Add)
def good(m):return m.is_volume and m.body_count==1 and m.is_watertight and m.is_winding_consistent
def make(k,t):
 T=align(k);b=raw(k);punch=cutter(k,t);c=b-punch
 comp=sorted(c.decompose(),key=lambda h:-h.volume());c=comp[0]
 for tol in [None,.00001,.00008,.0003,.00075,.002]:
  o=c if tol is None else c.simplify(tol)
  m=clean(mesh(o),T);u=asstl(m);pr=m.copy().apply_transform(T);w=asstl(pr)
  if good(u) and good(w):break
 else:raise ValueError('nonmanifold')
 assert abs(m.volume-c.volume())<.5
 s=solid(u);ref0=solid(orig(k));errors=[];entries=[]
 for a,f in hardware(k):
  z=ref0^a;y=s^a
  errors.append(abs((z-y).volume())+abs((y-z).volume()))
  if f is not None:entries.append(abs((s^f).volume()))
 dest=here/'trial'/(k+'_%.4f'%t);dest.mkdir(exist_ok=True)
 m.export(dest/'cad.stl');pr.export(dest/'print.stl')
 oldm=ref(k)
 info=dict(k=k,threshold=t,simplify=tol,stock=b.volume(),pieces=[j.volume() for j in comp[1:]],volume=u.volume,genus=(2-u.euler_number)//2,p6g=oldm.volume,change=u.volume/oldm.volume-1,
  max_interface_err=max(errors),entry=max(entries,default=0.),min_print_z=w.bounds[0,2],max_print_z=w.bounds[1,2],print_transform=T,min_p6g_z=tm.load(old.parent/'P6G_FDM/print'/(k+'.stl')).bounds[0,2],bounds=u.bounds,watertight=good(u)and good(w),cad_sha256=sha(dest/'cad.stl'),print_sha256=sha(dest/'print.stl'))
 put(dest/'spec.json',info)
 print(k,t,round(info['change']*100,2),'%',info['genus'],len(comp)-1,round(max(errors),4),round(max(entries,default=0.),4),tol,round(w.bounds[0,2],3),flush=True)
 return info
if __name__=='__main__':
 for k in sys.argv[1:]:
  a=(.52,.66,.78) if k=='rear_tray' else (.15,.25,.37) if k=='trunk' else (.045,.105,.23)
  for t in a:
   try:make(k,t)
   except Exception as e:import traceback;traceback.print_exc()
