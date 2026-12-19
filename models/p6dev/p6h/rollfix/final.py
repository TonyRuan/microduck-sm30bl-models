from validate import *
class Final(Controller):
 def enter(self,k,g):
  super().enter(k,g)
  if k=='roll':
   self.seq=U['swing'].copy();self.seq[:,2]+=7.*RAD*np.interp(np.arange(len(self.seq)),[14,24,30,38],[0,1,1,0])
   self.seq[:,1]+=(6. if g[2]>-.22 else 4.)*RAD*np.interp(np.arange(len(self.seq)),[19,27,33,41],[0,1,1,0])
def run(k):
 m=apparatus({});d=setup(m,k);a=Final(m,d);dy=[];origin=None
 for i in range(500):
  u,phase=a.act(d)
  if phase=='rise':break
  if phase=='roll'and origin is None:origin=i
  d.ctrl[:]=u
  for j in range(20):
   limit(m,d);support({},d);mj.mj_step(m,d)
   if origin is not None:dy.append(d.qpos[7:].copy())
  if phase=='rest':break
 print(k,phase,origin,len(dy),fwd(d.qpos[3:7]),flush=True)
 np.save(P/f'final_{k}.npy',dy)
if __name__=='__main__':
 for k in CASES[int(sys.argv[1])::2]:run(k)
