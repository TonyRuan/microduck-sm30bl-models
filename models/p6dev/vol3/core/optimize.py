"""3D, per-cell HEX8 filtered SIMP. Inputs are read-only."""
from pathlib import Path
import sys,json,time,hashlib
here=Path(__file__).resolve().parent
old=here.parents[1]/'alltop/core'
sys.path.append(str(old))
from geom import *
import keel,plugs,hornfit,coupled
from scipy.spatial import cKDTree
from scipy.sparse import diags
import gc
from functools import lru_cache
def put(path,v): path.write_text(json.dumps(v,indent=1,ensure_ascii=False,default=lambda a:a.tolist(),allow_nan=False))
def read(path):return json.loads(path.read_text())
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def refpath(k):return old.parent/'P6G_Sim/P6/simulation/assets'/(k+'.stl')
def ref(k):return tm.load(refpath(k))
def params(k):
 if k=='rear_tray':return 1.34,.43,5.15
 if k=='trunk':return 1.72,.53,5.65
 if k.endswith('yaw_roll'):return 1.41,.64,4.25
 return 1.19,.65,3.9
@lru_cache(None)
def blank(k):
 f=here/f'data/{k}_blank.npz'
 if f.exists():return tm.Trimesh(**np.load(f))
 if k=='trunk':
  assert all((old/(h+'.npz')).exists()for h in ['pre_keel','yaw_excl','horn_source'])
  b=keel.keel(solid(orig(k)),simplify=False)
  for h in ports(k)[-1]['holes']:b-=keel.pin(3.08,np.array(h),np.array([0,0,-1]),3.53,6.35)
  for punch in plugs.tool(.615):b-=punch
  for side in ['left','right']:
   b-=hornfit.sweep(side,.66)
   for q in ['cheek','fork']:b-=coupled.shell(side,q,.61)
  b=max(b.decompose(),key=lambda j:j.volume())
  m=mesh(b)
 elif k=='rear_tray':
  from domain import cutter
  b=solid(tm.Trimesh(**np.load(old/(k+'_blank.npz'))))
  profile=b.transform(np.eye(3,4)[[2,0,1]]).slice(30).to_polygons()
  gap,=[Polygon(p[:,::-1])for p in profile if 45<Polygon(p).area<60]
  fill=cutter(gap.buffer(.15),1,25.41,37.98)
  b=b+fill+fill.mirror([0,1,0])
  m=mesh(b)
  print('shoulder blanks',gap.area,m.volume,flush=True)
 else:m=orig(k)
 np.savez_compressed(f,vertices=m.vertices,faces=m.faces)
 return m
def limits(k,pts):
 x,y,z=pts.T
 if k=='rear_tray':
  protect=(abs(y)>36.1)|(z<130.9)|(z>210.1)|(x>-44.4)|((x<-109.9)&(abs(z-170)<16))
  for u,h in [(-57.333333,211.555556),(-36.533333,176.088889)]:protect|=(np.hypot(x-u,z-h)<8.4)
 else:
  protect=x<x.min()-1
  for port in ports(k):
   n=np.array(port['normal']);r=pts-port['center'];ax=r@n;rad=np.linalg.norm(r-ax[:,None]*n,axis=1)
   protect|=(abs(ax)<5.6)&(rad<12.5)
   for h in port['holes']:
    r=pts-h;ax=r@n;rad=np.linalg.norm(r-ax[:,None]*n,axis=1)
    protect|=(abs(ax)<8)&(rad<6.6)
  if k=='trunk':
   protect|=(z<130.1)|((z>215)&(x<0)&(abs(y)>29.5))
  else:
   T=align(k);protect|=tm.transform_points(pts,T)[:,2]<1.8
 return protect
def solve(k,nit=34):
 dx,frac,rad=params(k);m=blank(k);p=prepare(m,dx,k);fe=FE(p)
 coords=p['cells'];active=~limits(k,coords);nv=active.sum()
 tree=cKDTree(coords[active]);h=tree.sparse_distance_matrix(tree,rad,output_type='coo_matrix')
 h.data=rad-h.data;H=(diags(1/np.ravel(h.sum(1)))@h).tocsr();del h,tree
 dv=H.T@np.ones(nv);x=np.full(nv,frac);eps=.0002;beta=10.
 c0,_=fe.response(np.ones(len(active)))
 def loss(z,pen):
  xp=H@z
  val=np.ones(len(active));val[active]=eps+(1-eps)*xp**pen
  c,e=fe.response(val)
  ratio=c/c0;obj=(np.mean(ratio**beta))**(1/beta)
  weights=(ratio/obj)**(beta-1)/c0/len(c0)
  grad=-H.T@((1-eps)*pen*xp**(pen-1)*(e[active]@weights))
  return obj,grad,c
 hist=[];density=[];xx=[]
 print('start',k,len(coords),nv,m.volume,flush=True)
 for it in range(nit):
  t=time.time();pen=min(3.0,1.4+it*.095);obj,df,c=loss(x,pen)
  if it==0:
   delta=np.random.default_rng(30525).uniform(-1,1,len(x));h=.0008
   numerical=(loss(x+delta*h,pen)[0]-loss(x-delta*h,pen)[0])/(2*h)
   check=dict(predicted=float(df@delta),centered_FD=float(numerical),relative_error=abs(numerical-df@delta)/abs(numerical))
   print(k,'FD',check,flush=True);assert check['relative_error']<.002
  move=.16 if it<14 else .105 if it<26 else .075
  a=0.;b=max(-df/dv)*1e5;step=x*np.sqrt(np.maximum(1.e-18,-df/dv))
  lo=np.maximum(.001,x-move);hi=np.minimum(1,x+move)
  for _ in range(54):
   l=(a+b)/2;y=np.clip(step/np.sqrt(l),lo,hi)
   if dv@y>nv*frac:a=l
   else:b=l
  d=H@x;change=np.abs(y-x)
  hist.append([it+1,pen,float(d.mean()),obj,change.max(),change.mean(),*list(c/c0)])
  density.append(d.astype(np.float32));xx.append(x.astype(np.float32))
  print(k,it+1,round(obj,5),round(change.mean(),4),np.round(c0/c,3),round(time.time()-t,2),flush=True)
  x=y
 np.savez_compressed(here/f'data/{k}.npz',active=active,cell_xyz=coords,inds=p['inds'],origin=p['origin'],dims=p['dims'],dx=dx,history=hist,density=density,design=xx,base_compliance=c0)
 q=dict(side=k,dx=dx,iterations=len(hist),radius=rad,fraction=frac,active_voxels=int(nv),all_voxels=len(active),variables=int(nv),gradient_check=check,columns=['iteration','p','volume_fraction','objective','delta_next','mean_delta']+p['cases'],history=hist,omitted=p['omitted'])
 put(here/f'data/{k}.json',q)
if __name__=='__main__':
 for k in sys.argv[1:]:solve(k);gc.collect()
