from extract import *
def solve(k,h,frac,radius,steps=42):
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
 dv=H.T@W;beta=16;f=FE(p);c0=f.response(np.ones(len(vv)))[0]
 q=prepare(old(k),h,k);ref=FE(q).response(np.ones(len(q['ids'])),True)[0]
 from scipy.linalg import eigh
 def loss(x,pen):
  rho=H@x;v=np.ones(len(vv));v[active]=.0002+.9998*rho[gi]**pen
  C,U=f.response(v,True);r,w=eigh(C,ref)
  J=np.mean(r**beta)**(1/beta)
  Y=(U@(w*np.sqrt((r/J)**(beta-1)/len(r))))[p['ids']]
  e=np.einsum('aik,ij,ajk->a',Y,p['ke'],Y,optimize=True)
  g=-H.T@(.9998*pen*rho**(pen-1)*np.bincount(gi,e[active]))
  return J,g,1/r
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
 np.savez_compressed(D/'mixed'/f'{k}.npz',cells=vv,group=g,xyz=xyz,rho=dens,vol=W,h=h,compliance=c0,**{f'map{i}':np.c_[u,I]for i,(u,I)in enumerate(meta)})
 (D/'mixed'/f'{k}.json').write_text(json.dumps(dict(dx=h,cases=p['cases'],frac=frac,radius=radius,iter=len(hist),fd_error=err,variables=len(W),active=int(W.sum()),cells=len(vv),history=hist),indent=1))

if __name__=='__main__':
 (D/'mixed').mkdir(exist_ok=True)
 for z in sys.argv[1:]:
  k=int(z);solve(k,*[(),(.72,.265,2.16),(.7,.49,2.1)][k])
  data=np.load(D/f'mixed/{k}.npz')
  from test import test
  tags=[]
  for t in [.12,.24,.4,.56,.70,.86]:
   tag='m'+str(round(t*100));proposal(k,data,t,tag);tags.append(tag)
  test(k,tags,[0,.76,.72][k])
