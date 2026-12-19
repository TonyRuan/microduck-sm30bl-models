from analyze7 import *
def prepare():
 global nominal,start,a0
 restore()
 nominal=np.load('new12ix0.npz')['ctrl'].copy()
 a0=rerun(nominal,96)
 rerun(nominal,49);start=current()
def adjust(y):
 t=np.arange(49,84);ctrl=nominal.copy()
 table=np.array(y).reshape(-1,4)
 for center,delta in zip([53,57,61,65,69,73],table):
  win=np.maximum(0,1.-abs(t-center)/4.)[:,None]
  ctrl[49:84,3:7]+=delta*win*RAD
  ctrl[49:84,13:15]-=delta[:2]*win*RAD
 return np.clip(ctrl,E.m.actuator_ctrlrange[:,0],E.m.actuator_ctrlrange[:,1])
def score(y):
 u=adjust(y)
 mj.mj_setState(E.m,E.d,start,st)
 a=solve(u[49:82])
 if len(a)<33:return 500,None
 p=a[:,:7].max(axis=0)
 z=np.mean(abs(a[-9:]-a0[73:82]),axis=0)[[8,9,10,11,12,14,16,18,19,20,21,22]]
 err=z@[1.,2.,.2,.1,8.,4.,4.,.06,.05,.08,.05,.03]
 value=err*.45+max(p[3]-.15,0)*10+max(p[0]-8.,0)*1.6+max(p[1]-7.65,0)*4.+p[4]*30+a[:,2].sum()*.13+max(0,p[5]-500)*.01
 return value,np.r_[p,a[:,2].sum(),a[-1,[8,9,10,16]]]
if __name__=='__main__':
 rng=np.random.default_rng(147)
 std=np.tile(np.array([11,14,7,12]),6)
 top=np.zeros((20,len(std)))
 top[4:,[1,5,9]]=12
 with Pool(3,initializer=prepare)as pool:
  prior=[]
  for j in range(26):
   args=generation(top,rng,std,j,66,max(.2,1-j*.032))
   res=list(pool.imap(score,args,chunksize=2))
   prior+= [(v,x,q)for x,(v,q)in zip(args,res)]
   prior=sorted(prior,key=lambda t:t[0])[:18]
   top=np.array([x for _,x,_ in prior]);v,x,q=prior[0]
   save(D/'evo3.json',prior)
   print(j,round(v,2),np.round(q,3),flush=True)
