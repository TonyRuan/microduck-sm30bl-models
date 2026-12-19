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
    mx=max(mx,n);lo=min(lo,h);diff=max(diff,n-h)
    speed=max(speed,abs(v[5]),abs(v[6]));peak=max(peak,d.qfrc_constraint[2])
    if mx>17 or diff>59.5 or speed>7.5:return None
   count+=1
 return [p,mx,lo,diff,speed,peak,pitch(d)]
if __name__=='__main__':
 rng=np.random.default_rng(547)
 args=[]
 for i in range(780):
  a=rng.uniform(205,320);r=rng.uniform(-44,-33)
  xy=rng.uniform([-46,-57,-4],[14,24,32])
  if i<180:xy=[-35,-24,20]
  t=rng.integers(7,16)
  p=[[int(t),a,*xy,-42,r],[30,rng.uniform(90,270),*xy,-42,rng.uniform(-44,-34)]]
  args.append(p)
 with Pool(3,initializer=boot)as pool:
  out=[x for x in pool.imap(runprofile,args,chunksize=3)if x]
  out.sort(key=lambda x:(x[1]+x[3]+x[4]*.4+max(0,x[5]-350)*.02+abs(x[6]+33)*.2));print(len(out),out[:2],flush=True)
  save(ROOT/'good.json',out)
