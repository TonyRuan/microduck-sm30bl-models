from cut import *
from scipy.ndimage import map_coordinates
for s in 'LR':
 print(s)
 obj=Shell(s,59);F=np.load(D/f'v59/field{s}.npz');v=obj.xyz;rgb=obj.rho
 x,y,z=v.T;y=abs(y)
 g=np.load(P/f'head_review/head_{s}.npz')
 contact=g['v'][g['gap'].min(0)<=.5]
 near=cKDTree(contact).query(v)[0]<9.
 mount=json.loads((D/'mounts.json').read_text())[s];t=v-mount['center']
 f1=(abs(t@mount['u'])<14)&(abs(t@mount['v'])<14)&(t@mount['normal']>-3)
 ls={'mount':f1,'ground':near,'seam':y<5.5,'front':x>127,'bill':((x>70)&(z<352)),'face':((x>115)&(y>40)&(z<401)),'lip':((z>345)&(z<352)&(x<45)),'skirt':((x<0)&(y<31)&(z<340)&(x>-15))}
 for sx in [-13.5,4.5]:
  ls['hinge'+str(sx)]=(np.hypot(x-sx,z-346)<6)
 fixed=F['fixed'];free=~fixed
 assert np.array_equal(fixed,np.logical_or.reduce(list(ls.values())))
 print('elements',len(fixed),'free',free.sum(),'fixed',fixed.sum(),'ratio',free.mean())
 nfixed=np.sum(list(ls.values()),axis=0)
 for k,m in ls.items():
  print(k,m.sum(),'unique',(m&(nfixed==1)).sum())
 print('rho ranges',np.histogram(rgb[free],bins=[0,.01,.1,.25,.5,.73,.9,1.01])[0],rgb[free].mean())
 reach=np.zeros_like(fixed);work=reach.copy();raw=reach.copy();filtered=reach.copy();region=reach.copy();cut=reach.copy()
 for tag,(rot,lo,hi,working,field) in obj.views.items():
  u=v@rot.T
  ok=(u>=lo).all(1)&(u<=hi).all(1);reach|=ok
  valid=ok&sh.contains_xy(working,*u[:,:2].T);work|=valid
  alpha=map_coordinates(field,(u[:,:2]-lo[:2])[:,::-1].T,order=1,cval=1.)
  pre=valid&(alpha<.73);raw|=pre
  sub=plane_shapes([p[:,::-1]+lo[:2] for p in find_contours(field,.73)])
  sub=sub.intersection(working).buffer(1.5).buffer(-1.5).intersection(working).buffer(-2.65).buffer(2.65-.06)
  post=ok&sh.contains_xy(sub,*u[:,:2].T);filtered|=post
  reg=np.zeros_like(fixed)
  for q,_,d0,d1,w in obj.regions(.73):
   if q==tag: reg|=(u[:,2]>d0)&(u[:,2]<d1)&sh.contains_xy(w,*u[:,:2].T)
  region|=reg
  print(tag,[(t.sum(),(t&free).sum()) for t in [ok,valid,pre,post,reg]])
 ch=obj.generate(.73,debug=True)
 for el in ch:
  tag=el[-1]['view'];w=Polygon(el[-1]['outline'])
  rot,lo,hi,working,field=obj.views[tag];u=v@rot.T
  cut|=(u[:,2]>lo[2])&(u[:,2]<hi[2])&sh.contains_xy(w,*u[:,:2].T)
 for k,a in dict(free=free,reach=reach,work=work,raw=raw,filtered=filtered,region=region,cut=cut).items():
  print(k,'all',a.sum(),'free',(a&free).sum(),'free% tot',round(100*(a&free).mean(),2),'free% free',round(100*(a&free).sum()/free.sum(),2),'low',(a&(rgb<.73)).sum(),'verylow',(a&(rgb<.1)).sum())
 print('cadvol',obj.A.volume(),sum(el[-1]['vol'] for el in ch))
 np.savez_compressed(f'./{s}.npz',xyz=v,fixed=fixed,reachable=reach,work=work,pre=raw,filtered=filtered,region=region,cut=cut,rho=rgb,**ls)
