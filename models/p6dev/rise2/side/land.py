from side import *
def begin(i):
 if i not in cache2:
  m,d,a=prep(i)
  d=setup(m,a['case'],a.get('pitch',0),a.get('roll',0))
  cache2[i]=d
 a=jobs[i];m=models[a.get('g',235)];m.geom_friction[m.geom_contype>0,0]=a.get('mu',.75)
 return m,copy.copy(cache2[i]),a
cache2={}
def eval1(i,u):
 m,d,a=begin(i)
 x=step(m,d,u,a)
 return np.r_[fwd(d.qpos[3:7]),d.qpos[2],np.linalg.norm(d.qvel),x]
def score(x):
 err=np.linalg.norm(x[:3]-[.724,.62,-.302])
 return 230*max(0,err-.066)+22*err+min(10,x[4])*1.9+np.maximum(x[5:7],0).sum()*60+70*(x[5:7].max()>.001)+x[8]*.8+.03*x[10]+.02*x[11]+.012*x[12]+max(0,x[13]-15)*10
def train(i):
 k=jobs[i]['case'];u0=U[k][:100];m,d,a=begin(i);base=m.key_ctrl[0]
 rng=np.random.default_rng(60388+i);rel=[j for j,a in enumerate(jobs)if a['case']==k]
 db=[]
 for j in range(800):
  if j==0:u=u0.copy()
  elif j==1:u=U[['right','fr'][i]][:100]
  elif j==2:u=np.tile(base,(100,1))
  elif j<17:u=base+(u0-base)*rng.uniform(.1,1.03,(1,15))
  else:
   par=db[rng.integers(0,min(len(db),[1,3,9][j%3]))][1]
   u=par.copy()
   t=np.arange(100);mid=rng.uniform(3,27 if i==0 else 50);dur=rng.uniform(8,24)
   w=np.maximum(0.,1.-abs(t-mid)/dur)*np.minimum(1.,(t+1.)/8.)
   delta=rng.normal(size=15)*[3,3,8,8,3,9,10,3,2,0,4,5,8,9,3]*RAD*rng.uniform(.12,1)
   profile=rng.integers(3)
   if profile==0:delta[0:5]=0;delta[10:15]=0
   if profile==1:delta[5:10]=0
   u+=w[:,None]*delta
   u=np.clip(u,*m.actuator_ctrlrange.T)
   if abs(np.diff(u,axis=0)).max()>6.9*RAD:continue
  q1=eval1(i,u[:63] if i==0 else u[:79]);q=score(q1)
  if j<3:print('first',j,np.round(q1,2),q,flush=True)
  if len(db)>7 and q>db[-1][0]+4:continue
  e=[q]+[score(eval1(a,u[:66] if i==0 else u[:84])) for a in (rel[3],rel[7])]
  sc=.55*np.max(e)+.45*np.mean(e)
  if not db or sc<db[0][0]:
   print('best',j,round(sc,2),np.round(q1,2),flush=True);np.save(k+'_land.npy',u)
  db.append((sc,u));db.sort(key=lambda t:t[0]);db=db[:12]
  if j%10==0:np.save(k+'_list.npy',[p[1]for p in db])
  if (H/'exit').exists():break
if __name__=='__main__':train(int(sys.argv[1]))
