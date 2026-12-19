import scan as s
from scan import np,mp,sys,json,D
from top import show
def start(base):
 s.init(base)
def pack(x,steps):
 t,h,a,n,p,off,*ctrl=x
 ctrl=dict(zip(indices,ctrl));return (t,h,a,n,p,off,ctrl,steps)
indices=[0,2,3,6,7,8,9,10,11,12,13,14,15,16,17,18,24,25,28]
scale=np.array([1.5,2,1.4,2,3,1.6,.006,.5,.38,.38,.38,.4,.36,.88,.55,.42,.28,1.55,.48,.41,.29,.16,.22,3,.14])
def loss(v):
 r=v['rms'];speed=v['dx']/(max(2.,v['sec']-.99))
 return r+.07*v['sum2']+.010*v['sat']+.07*max(0,v['vmax']-6.1)+.02*max(0,5.85-v['hgt'])+2*abs(max(0,.08-speed))+.003*max(0,v['yaw']-6)+1.1*abs(v['dy'])+.05*max(0,v['err']-1.)+1*max(0,3.6-v['sec'])
def run(file='post',base='simple',N='14',seed='475',mode='standard'):
 gen=np.random.default_rng(int(seed));s.init(base)
 starts=[(-10,-30,4,-10,-14,3),(-14,-22,4,-4,0,3),(-10,-26,4,-7,-8,4),(-10,-28,4,-8,-12,5),(-6,-36,4,-6,-14,5),(-10,-32,3,-11,-12,6),(-10,-22,5,-8,-10,6),(-14,-24,3,-8,-10,6)]
 if mode=='old':starts=[(-14,-10,4,0,-14,3)]
 X=[np.r_[v,s.p0[indices]] for v in starts]
 rec=[]
 with mp.Pool(8,initializer=start,initargs=(base,)) as workers:
  for j in range(int(N)):
   trial=X.copy() if j==0 else []
   steps=180 if j<6 else 250 if j<10 else 320
   while len(trial)<80:
    u=X[gen.integers(0,len(X))]
    if gen.random()<.4:u=(u+X[gen.integers(0,len(X))])*.5
    delta=scale*gen.normal(size=len(u))*gen.uniform(.30,1.05)*(1 if j<5 else .77 if j<9 else .56)
    delta[gen.random(len(u))<.45]=0
    v=u+delta
    if mode=='old':v[:6]=X[0][:6]
    v[0:6]=np.round(np.clip(v[0:6],[-16,-42,-6,-17,-14,0],[-2,-15,10,0,0,12]),1) if mode!='old' else v[0:6]
    v[6]=np.clip(round(v[6],3),.32,.37)
    if v[4]-v[0]+v[3]<-24:continue
    trial.append(v)
   stats=list(workers.imap(s.quick,[pack(v,steps) for v in trial]))
   for r in stats:r.update(gen=j,loss=loss(r))
   rec+=stats
   X=[trial[i]for i in np.argsort([r['loss'] for r in stats])[:12]]
   show(sorted(stats,key=loss),2)
   s.write(file,rec)
if __name__=='__main__':run(*sys.argv[1:])
