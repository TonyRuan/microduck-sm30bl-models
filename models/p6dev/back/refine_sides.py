from side import *
def runside(s):
 m,d=init(s);x=np.load(s+'_local.npy')
 t0=len(x)-140;buf=np.empty((20,8));T=np.empty((140,20,8))
 for u in x[:t0]:step(m,d,u,buf)
 h=copy.copy(d)
 for i,u in enumerate(x[t0:]):step(m,h,u,T[i])
 i,j=np.unravel_index(T[:,:,6].argmax(),(140,20));print(s,'peak',i,j,T[i,j],flush=True)
 rng=np.random.default_rng(567)
 start=max(0,i-6)
 for u in x[t0:t0+start]:step(m,d,u,buf)
 for k in range(100):
  y=x.copy();delta=rng.normal(size=15)*[.2,.2,.8,.8,.8,.5,.6,.2,.2,0,.2,.2,.6,.8,.7]
  w=np.hanning(13)
  y[t0+start:t0+start+13]+=delta*RAD*w[:,None]
  h=copy.copy(d);ok=True
  for ii in range(start,140):
   step(m,h,y[t0+ii],T[ii])
   if T[ii,:,1].max()>0 or T[ii,:,6].max()>7.635:ok=False;break
  if ok and np.linalg.norm(fwd(h.qpos[3:7])-[-.938,0,.347])<.03 and np.linalg.norm(h.qvel)<.12:
   print(s,k,T[:,:,6].max(),flush=True);np.save(s+'_extra',y);break
if __name__=='__main__':
 for t in sys.argv[1:]:runside(t)
