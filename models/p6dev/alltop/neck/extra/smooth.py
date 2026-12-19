from rob import *
def tool(t,strength,cx):
 v,r,fix,h=ext.field(k);origin=v.min(0)-h*5
 j=np.rint((v-origin)/h).astype(int);shape=j.max(0)+6
 vals=np.zeros(shape);vals[tuple(j.T)]=r
 dist,ix=edt(vals==0,return_indices=True)
 w=gaussian_filter(vals[tuple(ix)],.73)
 X,Y,Z=np.indices(shape)*h+origin[:,None,None,None]
 T=t-strength/(1+np.exp(-(X-cx)/3.2))
 y=np.minimum(T-w,(3.65-dist)*.33)
 lab,n=label(y>0);cnt=np.bincount(lab.ravel());y[(lab>0)&(cnt[lab]<10)]=-.1
 return isosurface(y,origin,h,.077)-guards(k)
s=solid(fromnpz(E/'raw.npz'));ext.source='extra'
for j,q in enumerate([(.65,.19,30),(.68,.25,38),(.69,.32,45),(.72,.37,44),(.74,.48,44),(.78,.56,43),(.83,.66,39),(.75,.67,48)]):
 t=f'm{j}'
 p=E/f'{t}.stl'
 u,e,lost=ext.export(k,s-tool(*q),p)
 m=u.apply_transform(pose(k))
 print('candidate',t,q,round(m.volume),np.round(check(m,1.54),4),flush=True)
