from fe import *
import shapely as sh
from scipy.spatial import cKDTree
from scipy.sparse import diags
read=lambda f:json.loads(f.read_text())
keys=['','F01_fixed_saddle','F02_moving_fork','F03_drive_cheek','F04_bearing_cover']
B=P/'topo/strong/P6F_Sim/P6/simulation/assets'
def solid(m):
 s=md.Manifold(md.Mesh64(np.ascontiguousarray(m.vertices),np.ascontiguousarray(m.faces,dtype=np.uint64)))
 assert s.status()==md.Error.NoError;return s
def mesh(s):
 q=s.to_mesh64();m=tm.Trimesh(q.vert_properties[:,:3],q.tri_verts); assert m.is_volume and m.body_count==1
 return m
def old(k):return tm.load(B/(keys[k]+'.stl'))
def blank(k):
 dest=D/'blank';dest.mkdir(exist_ok=True)
 name=keys[k]+'.stl'
 src=P.parent/('fit_42/servo/parts' if k==2 else 'compact_small/outputs/joint/parts')/name
 m=tm.load(src)
 if k==2:
  # Also release the original top opening outside the functional swept cylinder.
  web=md.Manifold.cube([17.6,5.,9.]).translate([-8.8,19.,27.7])-md.Manifold.cylinder(13,20.81,20.81,240).translate([0,0,26.])
  m=mesh(solid(m)+web)
 m.export(dest/name)
 return m
def area(k):
 circ=lambda x,y,r:sh.Point(x,y).buffer(r,quad_segs=40)
 def minus(p,L,r):return p.difference(sh.union_all([circ(x,y,r)for x,y in L]))
 if k==1:
  a=minus(sh.box(-19.0,8.1,-1.4,24.6),[(y,z) for y in [-16,-4]for z in [11,23]],5.08)
  b=sh.box(-2.45,-4.22,2.45,8.15).difference(circ(-4,11,5.08))
  return [(0,14.,20.,a.union(b))]
 if k==2:
  a=sh.box(-5.55,4.7,5.55,16.9).difference(circ(0,0,5.52))
  b=minus(sh.box(-7.7,-9.5,7.7,25.7),[(x,z)for x in (-5,5)for z in (11,23)],5.)
  c=sh.box(-9.5,27.0,9.5,37.35)
  return [(2,-16.,-8.5,a),(1,18.5,24.5,b.union(c))]
 if k==3:
  a=sh.union_all([sh.box(-7.2,0,7.2,22.),circ(0,0,10.2)]).difference(circ(0,0,5.25))
  a=minus(a,[(8.25,0),(-8.25,0),(0,-8.25),(0,8.25),(-5,19),(5,19)],4.92)
  return [(2,46.,52.,a)]
 a=circ(0,0,6.3).difference(circ(0,0,5.23))
 a=minus(a,[(-9.35,0),(9.35,0)],3.62)
 return [(2,-9.,-7.,a)]
def solve(k,h,frac,radius,steps=46):
 m=blank(k)
 print(k,'vol old blank',old(k).volume,m.volume,flush=True)
 p=prepare(m,h,k);vv=p['cells'];g=np.full(len(vv),-1);meta=[];xyz=[]
 for i,(a,lo,hi,shape)in enumerate(area(k)):
  uv=np.delete(vv,a,axis=1)
  ok=(vv[:,a]>=lo)&(vv[:,a]<=hi)&sh.contains_xy(shape,*uv.T)
  coord=uv[ok];full=coord.copy()
  if k!=1:coord[:,0]=abs(coord[:,0])
  cells,idx=np.unique(coord,axis=0,return_inverse=True)
  assert (g[ok]==-1).all()
  g[ok]=idx.ravel()+len(xyz)
  meta.append((full,g[ok]));xyz.extend(np.c_[cells,1000*i+np.zeros(len(cells))])
 active=g>=0;gi=g[active];W=np.bincount(gi)
 print(k,'grid',len(vv),'free cols',len(W),'free cells',int(sum(W)),p['omitted'],flush=True)
 tree=cKDTree(xyz);H=tree.sparse_distance_matrix(tree,radius,output_type='coo_matrix')
 H.data=radius-H.data;H=diags(1/np.asarray(H.sum(1)).ravel())@H
 dv=H.T@W;beta=10;f=FE(p);c0=f.response(np.ones(len(vv)))[0]
 def loss(x,pen):
  rho=H@x;v=np.ones(len(vv));v[active]=.0002+.9998*rho[gi]**pen
  c,e=f.response(v);r=c/c0;J=np.mean(r**beta)**(1/beta)
  g=-H.T@(.9998*pen*rho**(pen-1)*np.bincount(gi,e[active]@((r/J)**(beta-1)/len(c0)/c0)))
  return J,g,c0/c
 t0=time.time();x=np.full(len(W),frac);hist=[];dens=[]
 for it in range(steps):
  pen=min(1.25+.11*it,3.);J,df,r=loss(x,pen)
  if not it:
   u=np.random.default_rng(120).uniform(-1,1,len(x));eps=.0003
   val=(loss(x+eps*u,pen)[0]-loss(x-eps*u,pen)[0])/(2*eps)
   err=abs(val-df@u)/abs(val)
   print('derivative err',err,flush=True);assert err<.001
  lo=0.;hi=np.max(-df/dv)*1e5
  for _ in range(64):
   lam=(lo+hi)/2
   new=np.clip(x*np.sqrt(np.maximum(1e-20,-df/lam/dv)),np.maximum(.001,x-.15),np.minimum(1.,x+.15))
   if new@dv>frac*sum(W):lo=lam
   else:hi=lam
  delta=max(abs(new-x));dens.append(H@x);hist.append([it+1,pen,J,delta,*r])
  if it%5==0:print(k,it,J,delta, time.time()-t0,flush=True)
  x=new
  if it>30 and delta<.004:break
 np.savez_compressed(D/f'{k}.npz',cells=vv,group=g,xyz=xyz,rho=dens,vol=W,h=h,compliance=c0,**{f'map{i}':np.c_[u,I]for i,(u,I)in enumerate(meta)})
 (D/f'{k}.json').write_text(json.dumps(dict(dx=h,cases=p['cases'],frac=frac,radius=radius,iter=len(hist),fd_error=err,variables=len(W),active=int(W.sum()),cells=len(vv),history=hist),indent=1))
if __name__=='__main__':
 for i in sys.argv[1:]:
  k=int(i);solve(k,*[(),(.72,.48,2.16),(.70,.44,2.1),(.50,.52,1.8),(.32,.6,1.1)][k])
