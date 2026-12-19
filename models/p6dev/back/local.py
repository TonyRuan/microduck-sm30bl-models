from side import *
def scan(s):
 if Path(s+'_best.npy').exists():return
 m,d=init(s);x=np.load(s+'_tune.npy')
 best=1e6;buf=np.empty((20,8));rng=np.random.default_rng(136)
 n=len(x)-140
 for u in x[:n]:step(m,d,u,buf)
 x=x[n:];path=x.copy()
 tt=np.arange(len(x));w=np.interp(tt,[0,10,21,32],[0.,1.,.6,0.])
 for i in range(240):
  p=path.copy()
  ix=[1,2,3,5,6,12,13,14]
  delta=rng.normal(size=len(ix))*np.array([.15,1,1,.3,.8,.7,.6,.2])[None,:]*([.018,.07,.17,.36,.8][i%5])
  p[:,ix]+=w[:,None]*delta*RAD
  y=score(m,copy.copy(d),p)
  if y is None:continue
  if y[0]<best:
   best=y[0];print(s,i,np.round(y,3),flush=True);np.save(s+'_local',np.vstack([np.tile(m.key_ctrl[0],(n,1)),p]));path=p
  if y[0]<5 and y[2]<.15 and y[3]<7.64 and y[4]==0:
   np.save(s+'_best',np.vstack([np.tile(m.key_ctrl[0],(n,1)),p]))
   break
if __name__=='__main__':
 with Pool(3)as pool:pool.map(scan,sys.argv[1:])
