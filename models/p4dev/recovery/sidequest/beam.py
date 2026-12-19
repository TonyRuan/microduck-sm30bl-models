from validate_recovery import *
from coach import pitch,side
from multiprocessing import Pool
import sys
P=ROOT.parent
base=P.parent/'MicroDuck_SM30BL_P4/simulation/trainer.xml'
def start():
 global m,st,s0,z,b
 m=build(base);m.opt.timestep=.001
 z=mj.MjData(m);st=mj.mjtState.mjSTATE_INTEGRATION
 b=Controller(m)
 x=setup(m,'prone')
 s0=np.empty(mj.mj_stateSize(m,st))
 mj.mj_getState(m,x,s0,st)
def sim(args):
 state,profile,seq=args
 d=z
 mj.mj_setState(m,d,state,st)
 count=0
 fmax=0.; vmax=0.;emin=-1e3
 tar=m.key_ctrl[0].copy()
 for duration,rate,p,k,a,n,h in seq:
  tar[2:7]=m.key_ctrl[0,2:7]+np.array([p,k,a,n,h])*RAD-m.key_qpos[0,9:14]
  tar[12:15]=m.key_ctrl[0,12:15]-(tar[2:5]-m.key_ctrl[0,2:5])
  tar[9]=RAD
  for i in range(duration):
   d.ctrl[:]+=np.clip(tar-d.ctrl,-rate*RAD*.02,rate*RAD*.02)
   for j in range(20):
    v=d.qvel[6:];sl=v/WMAX
    m.actuator_forcerange[:,0]=-TMAX*np.clip((1+sl)*3,.0001,1.)
    m.actuator_forcerange[:,1]=TMAX*np.clip((1-sl)*3,.0001,1.)
    mj.mj_step(m,d)
    q=d.qpos[9:14];fmax=max(fmax,d.qfrc_constraint[2])
    if j%3==0:
     vmax=max(vmax,abs(d.qvel[6:]).max());emin=max(emin,max(np.maximum(q-m.jnt_range[3:8,1],m.jnt_range[3:8,0]-q))/RAD)
     if vmax>7.41 or emin>-.08 or fmax>630:return None
   count+=1
 state2=s0.copy();mj.mj_getState(m,d,state2,st)
 x=pitch(d);dx=d.qvel[4]/RAD;N=d.qpos[12]/RAD;H=d.qpos[13]/RAD;dN=d.qvel[11]/RAD
 P,K,A=d.qpos[9:12]/RAD
 err=abs(P+7)+.4*abs(K-14)+.4*abs(A-35)
 return state2,profile+seq,[x,dx,N,H,dN,err,float(fmax),float(vmax),float(emin)]
def grade(z):
 x,dx,n,h,v,e,f,s,ang=z[2]
 obj=abs(x+11)*.34+abs(x+11+dx*.13)*.24+.08*abs(n+16)+.025*abs(h)
 obj+=max(0,-37-n-.14*v)*.6+max(0,n+.12*v-10)*.65+max(0,s-6)*.5+max(0,f-300)*.02
 obj+=e*(.014 if x>5 else .045)+abs(dx)*.021+max(0,14+ang)*.03
 return obj
def sel(vals):
 q=[]
 for x in sorted(vals,key=grade):
  u=np.asarray(x[2][:6])
  if any(np.linalg.norm((u-np.asarray(c[2][:6]))/[5,35,6,9,50,14])<1.5 for c in q):continue
  q.append(x)
  if len(q)>=23:break
 return q
def actions(prior,rng):
 p,k,a,n,h=prior[1][-1][2:]
 r=rng.random()
 if r<.33:p,k,a=-8,15,35
 if .33<r<.7:p,k,a=rng.uniform([-45,-45,-25],[30,25,47])
 if rng.random()>.35:h=rng.uniform(-12,48)
 if prior[2][2]>-26:n=rng.uniform(-22,15)
 else:n=15
 return [(7,float(rng.uniform(85,265)),p,k,a,n,h)]
def candidate(x):
 p=x[1]
 t=0
 out=[]
 for dur,*args in p:
  t+=dur;out.append([round(.02*t,2),*args])
 return out
if __name__=='__main__':
 start()
 rng=np.random.default_rng(38837)
 profiles=[]
 for name in ['v5.json','v7.json']:
  for row in json.loads((P/name).read_text()):
   p=row[1];low=0;seq=[]
   for stop,*cmd in p:
    high=min(28,int(np.ceil(stop*50)))
    if high>low:seq.append((high-low,*cmd))
    low=high
   profiles.append(seq)
 with Pool(3,initializer=start)as pool:
  possible=[x for x in pool.map(sim,[(s0,[],q)for q in profiles])if x is not None]
  print('seeds',len(possible),flush=True)
  for i in range(13):
   if not possible:break
   trials=[]
   for _ in range(290):
    last=possible[rng.integers(len(possible))]
    trials.append((last[0],last[1],actions(last,rng)))
   ok=[x for x in pool.map(sim,trials,chunksize=4)if x is not None]
   possible=sel(ok)
   if not possible:break
   best=possible[0]
   print(i,len(ok),len(possible),grade(best),np.round(best[2],1),flush=True)
   save(ROOT/f'beam{i}.json',[[candidate(x),x[2]]for x in possible])
