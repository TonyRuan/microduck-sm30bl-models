from beam import *
import beam
def boot():
 start()
 d=setup(beam.m,'back')
 mj.mj_getState(beam.m,d,beam.s0,beam.st)
def runprofile(p):
 m=beam.m
 d=beam.z
 mj.mj_setState(m,d,beam.s0,beam.st)
 seq=[(i if i else 1,*t)for i,*t in p]
 d.time=0;count=0;b=beam.b;b.reset(d)
 peak=0;speed=0;mx=-40;diff=-80;lo=50
 for stop,rate,P,K,A,N,H in seq:
  tar=m.key_ctrl[0].copy()
  tar[2:7]+=np.array([P,K,A,N,H])*RAD-m.key_qpos[0,9:14]
  tar[12:15]-=tar[2:5]-m.key_ctrl[0,2:5]
  tar[9]=RAD
  while count<stop:
   d.ctrl[:]+=np.clip(tar-d.ctrl,-rate*RAD*.02,rate*RAD*.02)
   for j in range(20):
    v=d.qvel[6:];sl=v/WMAX
    m.actuator_forcerange[:,0]=-TMAX*np.clip((1+sl)*3,.0001,1.)
    m.actuator_forcerange[:,1]=TMAX*np.clip((1-sl)*3,.0001,1.)
    mj.mj_step(m,d)
    n=d.qpos[12]/RAD;h=d.qpos[13]/RAD
    mx=max(mx,n);lo=min(lo,h);diff=max(diff,1.22*n-h)
    speed=max(speed,abs(v[5]),abs(v[6]));peak=max(peak,d.qfrc_constraint[2])
    if mx>17.7 or diff>61.8 or speed>7.55:return None
   count+=1
 return [p,mx,lo,diff,speed,peak,pitch(d)]
def score(z):return z[1]+.7*max(0,z[3]-60)+max(z[4]-6.6,0)+max(0,z[5]-420)*.001
if __name__=='__main__':
 rng=np.random.default_rng(206)
 examples=[[[[11,240,-35,-24,20,-43,-23],[18,220,-20,-35,8,-43,-33],[30,185,-35,-26,20,-32,-31]]]]
 def modify(old,f):
  t=np.array(old[0],float)
  if t.shape[0]==2:t=np.vstack([t[0],t[1],t[1]]);t[1,0]=19
  x=t+rng.normal(size=(3,7))*np.array([3,34,16,16,14,6,5.5])*f
  x=np.clip(x,[5,95,-49,-72,-41,-49,-39],[33,335,43,36,55,-12,-7])
  x[0,0]=min(13,x[0,0]);x[1,0]=min(24,max(x[0,0]+5,x[1,0]));x[-1,0]=30
  return [[int(round(a[0])),*a[1:]]for a in x]
 with Pool(3,initializer=boot)as pool:
  top=[]
  for j in range(12):
   old=top[:9]if top else examples[:100]
   args=[modify(old[rng.integers(len(old))],max(.30,1-j*.067))for i in range(100)]
   out=[x for x in pool.imap(runprofile,args,chunksize=3)if x]
   top=sorted(top+out,key=score)[:24]
   if not top:continue
   save(ROOT/'sensitive.json',top)
   print(j,len(out),np.round(top[0][1:],2),flush=True)
