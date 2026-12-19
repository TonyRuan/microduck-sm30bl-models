from evolve import *
import top, select_best as sb
from pads import path
from ast import literal_eval
def ps(v):
 z=json.loads(v['ctrl'])
 return np.r_[[v[k]for k in 't h a n p off'.split()],[z[str(k)]for k in indices]]
def objective(v):
 r=v['rms'];speed=v['dx']/max(3.,v['sec']-.98)
 return r+.076*v['sum2']+.013*v['sat']+.021*max(0,v['vmax']-6.1)+.02*max(0,5.92-v['hgt'])+3.5*abs(max(0,.085-speed))+1*abs(max(0,speed-.094))+.002*max(0,v['yaw']-6)+.46*abs(v['dy'])+.05*max(0,v['err']-1.)+1*max(0,8-v['sec'])
def run(file='lite',n='9',shape='None',seed='1019'):
 t=literal_eval(shape)
 gen=np.random.default_rng(int(seed));base=top.load('full_post_plain4')
 X=[ps(v) for v in sorted(base,key=objective)[:15]]
 rec=[]
 with mp.Pool(8,initializer=s.init,initargs=('simple',path(t))) as workers:
  for j in range(int(n)):
   trial=X.copy() if j==0 else []
   steps=400 if j<6 else 580
   while len(trial)<72:
    u=X[gen.integers(0,len(X))]
    if gen.random()<.36:u=(u+X[gen.integers(0,len(X))])*.5
    delta=scale*gen.normal(size=len(u))*gen.uniform(.15,.7)*(1 if j<4 else .7)
    delta[gen.random(len(u))<.52]=0
    v=u+delta
    v[0:6]=np.round(np.clip(v[0:6],[-16,-42,-6,-17,-14,0],[-2,-15,10,0,0,14]),1)
    v[6]=np.clip(round(v[6],3),.32,.37)
    if v[4]-v[0]+v[3]<-24:continue
    trial.append(v)
   stats=list(workers.imap(s.quick,[pack(v,steps) for v in trial]))
   for r in stats:r.update(gen=j,loss=objective(r),shape=str(t))
   rec+=stats
   X=[trial[i]for i in np.argsort([r['loss'] for r in stats])[:12]]
   show(sorted(stats,key=objective),2)
   s.write(file,rec)
if __name__=='__main__':run(*sys.argv[1:])
