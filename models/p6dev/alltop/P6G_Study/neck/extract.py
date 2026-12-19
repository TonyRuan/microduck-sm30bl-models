"""Millimetre assembly space, retain P6F-to-printer datum; no support structures."""
from system_base import *
from skimage.measure import find_contours
import io
source='field'
def field(k):
 data=np.load(D/f'{source}/field{k}.npz')
 return data['xyz'],data['rho'][-1],data['fixed'],read(D/f'{source}/trace{k}.json')['spec']['dx']
def necktool(k,threshold):
 # Project final optimized densities onto web and average symmetric sides. Open through X.
 v,r,fix,h=field(k);origin=v[:,1:].min(0)
 j=np.rint((v[:,1:]-origin)/h).astype(int);shape=j.max(0)+1
 count=np.zeros(shape);field2=np.zeros(shape)
 np.add.at(count,tuple(j.T),1);np.add.at(field2,tuple(j.T),r)
 field2=np.divide(field2,count,out=np.ones(shape),where=count>0)
 from scipy.ndimage import map_coordinates
 yy=np.arange(-12.,6.05,.12);zz=np.arange(239,280,.12);y,z=np.meshgrid(yy,zz,indexing='ij')
 def interp(y,z):return map_coordinates(field2,[(y-origin[0])/h,(z-origin[1])/h],order=3)
 val=gaussian_filter((interp(y,z)+interp(-6-y,z))/2,3.8)
 f=np.minimum.reduce([threshold-val,276.9-z,z-242.1,4.5-abs(y+3.)])
 cutters=[]
 for c in find_contours(f,0):
  p=Polygon(c*.12+[yy[0],zz[0]]).buffer(-.54).buffer(.54).simplify(.028)
  if p.area<1.0:continue
  for poly in getattr(p,'geoms',[p]):
   q=np.array(poly.exterior.coords)[:-1]
   q=q if poly.exterior.is_ccw else q[::-1]
   cut=md.CrossSection([q]).extrude(100).transform([[0,0,1,0],[1,0,0,0],[0,1,0,0]])
   cutters.append(cut)
 if not cutters:return md.Manifold()
 return md.Manifold.batch_boolean(cutters,md.OpType.Add)
def guards(k):
 a=[]
 for q in ports(k):
  origin=np.array(q['center']);n=np.array(q['normal']);u=np.array(q['u']);v=np.array(q['v'])
  a.append(md.Manifold.cube([22.2,22.2,7.6],True).transform(np.column_stack((u,v,n,origin+.9*n))))
  for h in q['holes']:
   a.append(md.Manifold.cylinder(10.,5.,5.,48).transform(np.column_stack((u,v,n,h-1.1*n))))
 return md.Manifold.batch_boolean(a,md.OpType.Add)
def headtool(k,threshold):
 v,r,fix,h=field(k);origin=v.min(0)-h*5
 j=np.rint((v-origin)/h).astype(int);shape=j.max(0)+6
 vals=np.zeros(shape);vals[tuple(j.T)]=r
 dist,ix=edt(vals==0,return_indices=True)
 w=gaussian_filter(vals[tuple(ix)],.73)
 y=np.minimum(threshold-w,(3.65-dist)*.33)
 lab,n=label(y>0);cnt=np.bincount(lab.ravel());y[(lab>0)&(cnt[lab]<10)]=-.1
 return isosurface(y,origin,h,.077)-guards(k) if y.max()>0 else md.Manifold()
def export(k,s,dest):
 # An isolated bubble with negative orientation would be filled by this operation.
 # Verify separately by exact booleans that restored stock is never exceeded.
 comp=sorted(s.decompose(),key=lambda q:-q.volume())
 full=comp[0]
 ti=np.linalg.inv(pose(k))
 for e in [0.,.00018,.0008,.004,.012,.022,.042]:
  b=full if e==0 else full.simplify(e)
  m=mesh(b);m.apply_transform(ti)
  data=m.export(file_type='stl')
  u=tm.load(io.BytesIO(data),file_type='stl')
  u.update_faces(u.nondegenerate_faces(height=1.e-10));u.remove_unreferenced_vertices()
  if not u.is_volume:continue
  components=sorted(u.split(only_watertight=False,repair=False),key=lambda x:-x.volume)
  if len(components)>1:u=components[0]
  data=u.export(file_type='stl')
  u=tm.load(io.BytesIO(data),file_type='stl')
  if u.is_volume and u.body_count==1 and len(u.split(only_watertight=False))==1 and solid(u).status()==md.Error.NoError:
   dest.parent.mkdir(parents=True,exist_ok=True)
   dest.write_bytes(data)
   return u,e,[float(i.volume())for i in comp[1:]]
 raise ValueError((k,dest))
def path(k,t):return D/f'candidates/{t if isinstance(t,str) else "r"+str(round(t*100)).zfill(2)}/{k}.stl' 
def run(k,ts):
 original=loadpart(k);s=solid(gross(k));ext=tm.load(PR/(k+'.stl')).bounds
 for t in ts:
  c=necktool(k,t) if k.startswith('neck')else headtool(k,t)
  try:
   u,e,lost=export(k,s-c,path(k,t if source=='field'else f's{round(t*100):02d}'))
   print(k,t,'volume',round(u.volume),'fraction',round(u.volume/original.volume,4),'ext',abs(u.bounds-ext).max().round(4),'eps',e,'islands',len(lost),round(sum(lost)),flush=True)
  except Exception as exc:print('failed',exc,flush=True)
if __name__=='__main__':
 if sys.argv[-1]=='--spectral':source='spectral';sys.argv.pop()
 run(sys.argv[1],list(map(float,sys.argv[2:])))
