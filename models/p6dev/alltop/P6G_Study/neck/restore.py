from system_base import *
from scipy.ndimage import map_coordinates
def restore(k,dx=.53):
 # Full blank was itself motion & service relieved. Only add substantial islands inside old periodic pocket region.
 edges=geomEdges(k,dx);org=np.array([e[0]for e in edges])+dx*.5
 old=loadpart(k);raw=fromnpz(D/f'prior/{k}.npz')
 prior=tm.load(ROOT/f'compact_small/reference/head_link_meshes/{k}.stl')
 oldgrid=grid(old,edges);rawgrid=grid(raw,edges)
 d=edt(~grid(prior,edges))*dx
 ix=np.argwhere(rawgrid)
 v=org+ix*dx
 ok=~protect(k,v);P=pose(k);pp=(v-P[:3,3])@P[:3,:3]
 ok &= (pp.min(1)>1.0)&((pp<tm.load(PR/(k+'.stl')).bounds[1]-1.0).all(1))
 for p in ports(k):
  n=np.array(p['normal'])
  for h in p['holes']:
   t=v-h;r=t@n
   ok&=np.linalg.norm(t-r[:,None]*n,axis=-1)>4.65
 # Additional guard against the *existing* carrier during roll, including compensated interpolation.
 if k=='head_yaw_roll':
  cc='head_carrier';m=gross(cc);ee=geomEdges(cc,dx)
  start=np.array([a[0]for a in ee])+dx*.5
  edt0=edt(~grid(m,ee))*dx
  c0=np.array([16.0724876,-.18,361.216752])
  for angle in range(-17,18):
   A=tm.transformations.rotation_matrix(np.radians(angle),[1,0,0])[:3,:3]
   w=((v-c0)@A+c0-start)/dx
   ok&=map_coordinates(edt0,w.T,order=1,cval=100.)>1.85
 full=np.zeros_like(oldgrid);full[tuple(ix.T)]=ok
 pocket=full & ~oldgrid & (d>3.22)
 idd,n=label(pocket)
 mass=np.bincount(idd.ravel())*dx**3
 pocket&=(mass[idd]>4.)
 # Keep the added material inside the earlier stock with smoothed transitions into existing material.
 a=full & (edt(~pocket)*dx<1.38)
 addv=gaussian_filter(a.astype('f'),.90)-.50
 if np.max(addv)>0:
  fil=isosurface(addv,org,dx,.058)^solid(raw)
  fil=md.Manifold.batch_boolean([q for q in fil.decompose()if q.volume()>5],md.OpType.Add)
  # Use a second STL-independent solid for restoration to avoid micron-size boolean cracks
  out=max((solid(old)+fil).decompose(),key=lambda q:q.volume())
 else:out=solid(old)
 b=mesh(out)
 print(k,round(pocket.sum()*dx**3),b.is_volume,old.volume,b.volume,len(b.faces),flush=True)
 np.savez_compressed(D/f'prior/stock_{k}.npz',v=b.vertices,f=b.faces)
 solid(b)
if __name__=='__main__':
 for k in sys.argv[1:]or parts[:3]:restore(k)
