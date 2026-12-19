from smooth import *
q=np.array([source(i)[560:821]for i in range(80)])
t=np.arange(560,821)
base=q.reshape(-1,22)
def eval_delta(d):
 y=q.copy()
 y[:,:,7]+=np.radians(d)*profile(t)
 return gaps(y.reshape(-1,22)).reshape(len(q),-1)
for d in [6.65,6.,7.]:
 z=eval_delta(d);m=z.min(1)
 print('offset',d,'worst',m.min(),'quantiles',np.percentile(m,[0,10,50,90,100]),'hit',(m<0).sum(),'worst cases',np.argsort(m)[:7],flush=True)
a=eval_delta(0)
i,tbad=np.where(a<.81);x=q[i,tbad]
lo=np.zeros(len(x));hi=lo+10.
for it in range(11):
 mid=.5*(lo+hi);y=x.copy();y[:,7]+=np.radians(mid)
 ok=gaps(y)>=.8
 hi=np.where(ok,mid,hi);lo=np.where(ok,lo,mid)
need=np.zeros_like(a);need[i,tbad]=hi
print('maximum',need.max(),np.unravel_index(need.argmax(),need.shape),'individual',[(i,need[i].max(),np.argmax(need[i])+560) for i in [75,0,10]],flush=True)
for u in range(0,len(t)-9,10):
 m=need[:,u:u+10]
 if m.max():print(t[u],m.max(),m[[75,0,10]].max(),flush=True)
np.save('needed.npy',need)
