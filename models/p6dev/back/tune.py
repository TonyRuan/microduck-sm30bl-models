from side import *
def scan(s):
 m,d=init(s);x=np.load(ROOT/'deliver/back_roll.npy')
 best=1e6;buf=np.empty((20,8));rng=np.random.default_rng(1389)
 tt=np.arange(len(x));w=np.interp(tt,[0,10,21,32],[0.,1.,.6,0.])
 for i in range(300):
  if i%8==7:step(m,d,m.key_ctrl[0],buf)
  p=x.copy()
  ix=[1,2,3,5,6,12,13,14]
  delta=rng.normal(size=len(ix))*np.array([.15,1,1,.3,.8,.7,.6,.2])[None,:]*([.12,.4,1.,2.][(i//2)%4])
  p[:,ix]+=w[:,None]*delta*RAD
  y=score(m,copy.copy(d),p)
  if y is None:continue
  if y[0]<best:
   best=y[0];print(s,i,np.round(y,3),flush=True);np.save(s+'_tune',np.vstack([np.tile(m.key_ctrl[0],((i+1)//8,1)),p]))
  if y[0]<5 and y[2]<.15 and y[3]<7.64 and y[4]==0:
   np.save(s+'_best',np.vstack([np.tile(m.key_ctrl[0],((i+1)//8,1)),p]))
   break
if __name__=='__main__':
 with Pool(3)as pool:pool.map(scan,sys.argv[1:])
