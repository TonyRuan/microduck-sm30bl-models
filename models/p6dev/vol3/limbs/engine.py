"""Independent 3-D voxels, no mirrored or column-linked design variables."""
from pathlib import Path
import sys, json, time, hashlib, io
import numpy as np, trimesh as tm, manifold3d as md
from scipy.spatial import cKDTree
from scipy.sparse import diags
from scipy.linalg import eigh,eigvalsh
D=Path(__file__).resolve().parent
P=D.parents[1]; L=P/'alltop'; G=L/'P6G_Sim/P6/simulation'
sys.path[:0]=[str(L/'joint'),str(L/'leg')]
import fe,solve,robust,anatomy
from design import keys,solid
read=lambda f:json.loads(f.read_text())
def write(f,v):
 f.parent.mkdir(exist_ok=True,parents=True);f.write_text(json.dumps(v,ensure_ascii=False,indent=1,default=lambda x:x.tolist(),allow_nan=False))
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
names=keys[1:]+[f'{s}_{k}' for k in ('thigh','shin','foot')for s in ('left','right')]
params={1:(.72,.51,2.06),2:(.70,.70,2.16),3:(.48,.54,1.53),4:(.315,.57,.95),'thigh':(1.07,.75,2.92),'foot':(1.41,.79,3.70),'shin':(1.32,.74,3.5)}
dxs={1:[.76,.64],2:[.72,.62],3:[.52,.45],4:[.36,.30],'thigh':[1.21,.97],'foot':[1.33,1.19],'shin':[1.49,1.27]}
class Part:
 def __init__(self,name):
  self.name=name;self.joint=name.startswith('F')
  self.info=read(L/'changes.json')[name]
  self.src=G/self.info['file'];self.file=L/'P6G_FDM/print'/(name+'.stl')
  self.mat=np.eye(4)
  if self.joint:
   self.k=keys.index(name)
   self.stock_file=L/'joint/blank'/(name+'.stl')
   if self.k==2:self.stock_file=P.parent/'fit_42/servo/parts'/(name+'.stl')
   self.print_T=np.array(read(P.parent/'compact_small/outputs/joint/print/print_placement.json')[name]['local_to_print'])
  else:
   self.k=name.split('_')[-1]
   self.stock_file=L/'leg/stock/cad'/(name+'.stl')
   self.dom=robust.Hard(name)
   if name.startswith('right'):self.mat[1,1]=-1
   self.print_T=np.linalg.inv(self.dom.T)
   if self.k=='foot':
    self.contacts=np.array(read(L/'leg/stock/source.json')[name]['sole_centers_cad_mm']);self.contacts[:,1]=abs(self.contacts[:,1])
  self.stock=tm.load(self.stock_file).apply_transform(self.mat)
  self.old=tm.load(self.src).apply_transform(self.mat)
  t=self.old.copy().apply_transform(self.print_T)
  assert np.allclose(t.bounds,tm.load(self.file).bounds,atol=.0002),(t.bounds,tm.load(self.file).bounds)
 def prepare(self,m,h):
  if self.joint:return fe.prepare(m,h,self.k)
  org,inds,skip=solve.cells(m,h,self.stock)
  offsets,ke=solve.local_matrix(h)
  ijk,ii=np.unique((inds[:,None]+offsets).reshape(-1,3),axis=0,return_inverse=True)
  xyz=org+ijk*h;ids=(3*ii.reshape(-1,8,1)+np.arange(3)).reshape(-1,24)
  free,f,patches=self.dom.bc(xyz,h)
  cases=['Fx','Fy','Fz','Mx','My','Mz','ecc0','ecc3']+(['fall'+str(i) for i in range(5)]if self.k=='thigh'else [])
  if self.k=='foot':cases=['heelL','heelR','inner','outer','toeL','toeR','heelFx','heelFy','heelFz','toeFx','toeFy','toeFz']
  return dict(ids=ids,ke=ke,free=free,f=f,dof=xyz.size,nodes=xyz,inds=inds,cells=org+(inds+.5)*h,origin=org,dx=h,cases=cases,omitted=skip)
 def active(self,p):
  x,y,z=p['cells'].T;k=self.k
  def dist(centers):return cKDTree(centers).query(p['cells'])[0]
  if k==1:
   # Conservative bilateral plate seats and both stiffened bearing supports.
   ok=(abs(x)>14.25)&(z>-.75)&(z<26.35)
   for y0 in (-16,-4):
    for z0 in (11,23):ok&=np.hypot(y-y0,z-z0)>4.84
   ok|=(z>24.9)&(abs(x)>9.9)&(abs(y+10)>17.)&(z<27.7)
   ok|=(z<-2.)&(z>-6.)&(abs(x)>13.)&(abs(y)<3.)
  elif k==2:
   ok=((y>17.9)&(z<38.3))|((z<-9.25)&(y>4.1))
   ok&=(np.hypot(x,y)>6.1)
   for x0 in (-5,5):
    for z0 in (11,23):ok&=np.hypot(x-x0,z-z0)>4.9
   ok&=~((abs(x)>11.)&(z>23.9))
   ok&=~((abs(x)>8.15)&(z<27)&(z>6))
  elif k==3:
   ok=(z>47.6)&(np.hypot(x,y)>5.16)
   for x0,y0 in [(8.25,0),(-8.25,0),(0,8.25),(0,-8.25),(-5,19),(5,19)]:ok&=np.hypot(x-x0,y-y0)>4.45
  elif k==4:
   ok=(z<-7.56)&(np.hypot(x,y)>5.42)&(np.hypot(abs(x)-9.35,y)>3.45)
  elif k=='thigh':
   ok=y>105.4
   ok&=dist([(-48.,128.,158.),(-48.,128.,92.),(23.,128.,141.),(-63.,128.,126.),(-25.,128.,158.)])>5.45
   # Protect shell edges and service slots only in their immediate vicinity.
   if not hasattr(self,'rim'):
    m=self.stock;sel=m.edges_unique[np.all(m.vertices[m.edges_unique][:,:,1]>128.55,axis=1)]
    cnt=np.zeros(len(m.edges_unique),int);np.add.at(cnt,m.edges_unique_inverse.reshape(-1,3)[m.triangles[:,:,1].min(1)>128.55],1)
    lines=m.vertices[m.edges_unique[cnt==1]]
    self.rim=np.concatenate([np.linspace(u,v,max(2,round(np.linalg.norm(u-v)*1.8)))for u,v in lines])
   ok&=dist(self.rim)>2.6
  elif k=='shin':
   ok=~((x<-43.6)&(y>78.5)&(z>69.5))
   ok&=~((x< -47.5)&(y>74.)&(z>82.4))
   for y0 in (62.9,74.9):
    for z0 in (44.048,56.048):ok&=np.hypot(y-y0,z-z0)>5.74
   ok&=~((x<-27.7)&(z<60.8)&(y<81.))
   ok&=~((x>-19.)&(z<48.))
  else:
   ok=(dist(self.contacts)>5.0)&(x>-64)&(z>9.5)
   ok&=~((abs(x+48.96)<12.6)&(abs(y-78.9)<13.5))
  # Shield every boundary node by physical distance, not a projected wall column.
  live=np.any(p['f'].reshape(-1,3,len(p['cases']))!=0,axis=(1,2))
  live[np.setdiff1d(np.arange(p['dof']),p['free'])//3]=True
  ok&=dist(p['nodes'][live])>p['dx']*1.58
  return ok
def fingerprint(p):
 f=p['f'];N=p['nodes'];v=np.any(f.reshape(len(N),-1)!=0,axis=1);j=np.setdiff1d(np.arange(p['dof']),p['free'])
 return hashlib.sha256(np.r_[N[v].ravel(),f.reshape(len(N),-1)[v].ravel(),N[j//3].ravel(),j%3].tobytes()).hexdigest()
def calc(a,m,h):
 p=a.prepare(m,h)
 A=fe.FE(p).response(np.ones(len(p['cells'])),True)[0]
 return (A+A.T)/2,fingerprint(p),int(p['omitted'])
def do(name,steps=34):
 a=Part(name);h,frac,rad=params[a.k];t=time.time()
 p=a.prepare(a.stock,h)
 sel=a.active(p);xyz=p['cells'][sel]
 print(name,'all',len(sel),'independent',len(xyz),'lost',p['omitted'],flush=True)
 tree=cKDTree(xyz)
 H=tree.sparse_distance_matrix(tree,rad,output_type='coo_matrix').tocsr()
 H.data=rad-H.data;H=diags(1/np.ravel(H.sum(1)))@H
 dv=H.T@np.ones(len(xyz));beta=10
 ref,key,om=calc(a,a.old,h)
 assert key==fingerprint(p)
 fea=fe.FE(p)
 def target(x,pen):
  d=H@x;v=np.ones(len(sel));v[sel]=.0002+.9998*d**pen
  C,U=fea.response(v,True)
  if a.joint:
   r,w=eigh((C+C.T)/2,ref)
  else:r=np.diag(C)/np.diag(ref);w=np.diag(1/np.sqrt(np.diag(ref)))
  J=np.mean(r**beta)**(1/beta)
  Y=(U@(w*np.sqrt((r/J)**(beta-1)/len(r))))[p['ids'][sel]]
  e=np.einsum('aik,ij,ajk->a',Y,p['ke'],Y,optimize=True)
  return J,-H.T@(.9998*pen*d**(pen-1)*e),1/r
 x=np.full(len(xyz),frac);hist=[];dens=[]
 for it in range(steps):
  pen=min(1.25+.117*it,3.);J,df,r=target(x,pen)
  if not it:
   u=np.random.default_rng(1144).uniform(-1,1,len(x));eps=.00022
   val=(target(x+eps*u,pen)[0]-target(x-eps*u,pen)[0])/(2*eps)
   err=abs(val-df@u)/max(1e-7,abs(val))
   print(name,'derivative',err,flush=True);assert err<.004
  lo=0.;hi=np.max(-df/dv)*1e4;move=.13 if it<16 else .07 if it<24 else .035
  for _ in range(50):
   lam=(lo+hi)/2
   new=np.clip(x*np.sqrt(np.maximum(1e-20,-df/lam/dv)),np.maximum(.001,x-move),np.minimum(1.,x+move))
   if new@dv>frac*len(x):lo=lam
   else:hi=lam
  delta=max(abs(new-x));dens.append((H@x).astype('f4'));hist.append([it+1,pen,J,delta,*r])
  if it%10==0 or it==steps-1:print(name,it,round(J,5),round(delta,4),round(time.time()-t,2),flush=True)
  x=new
 post=D/'fields';post.mkdir(exist_ok=True)
 np.savez_compressed(post/f'{name}.npz',cells=p['cells'],active=sel,org=p['origin'],inds=p['inds'],rho=dens,h=h,compliance=ref)
 write(post/f'{name}.json',dict(dx=h,cases=p['cases'],frac=frac,radius=rad,iterations=len(hist),fd_error=err,variables=len(x),all_cells=len(sel),omitted=p['omitted'],nodes=key,history=hist))
if __name__=='__main__':
 for name in sys.argv[1:]:
  try:do(name)
  except Exception as e:
   import traceback
   traceback.print_exc()
