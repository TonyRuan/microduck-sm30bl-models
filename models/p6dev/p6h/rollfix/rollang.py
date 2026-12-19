from validate import *
def sample(a):
 mats=[]
 for k in CASES:
  q=loadstate(k+'init');seq=U['swing'].copy();seq[:,2]+=7.*RAD*np.interp(np.arange(140),[14,24,30,38],[0,1,1,0])
  seq[:,1]+=a*RAD*np.interp(np.arange(140),[19,27,33,41],[0,1,1,0])
  mat=[]
  for i in range(4,36):
   q.ctrl[:]=seq[i]
   for j in range(20):
    limit(m,q);support({},q);mj.mj_step(m,q);mat.append(q.qpos[7:].copy())
  mats.append(mat)
  ag=Tune(m,q);ag.angle=7.;ag.enter("roll",fwd(q.qpos[3:7]));ag.t=36;ag.abort=False;ag.seq=seq
  for _ in range(60):advance(q,ag.act(q)[0])
  print(a,k,round(fwd(q.qpos[3:7])[0],2),flush=True)
 np.save(P/f'roll{a}.npy',mats)
if __name__=='__main__':
 for a in [3,5,7,10,2,4,6,8,-3,-5][int(sys.argv[1])::2]:sample(a)
