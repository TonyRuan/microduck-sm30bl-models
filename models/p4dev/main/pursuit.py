from cadence import *
from release import SIM
base=read(D/'plan1.rank.json')[0]
P4=SIM/'balance.xml';rocker=SIM/'trainer.xml'
def plan(w):
 s=np.array(base['stand'])+np.clip(w[:5],-3.5,3.5)*[1.8,1.5,2.,1.7,1.65]
 s[1]=np.clip(s[1],-s[0]+s[2]-7,-s[0]+s[2]+3.5);s[1]=max(s[1],-36.5)
 p=np.array(base['parameters'])
 scale=np.array([.011,.5,.30,.035,.004,.25,.4,.65,.4,.69,.45,.25,.48,1.1,.42,.45,.29,.18,.009,.4,.011,.38,.4,.17,3.,.09,.09,.04,.069])
 i=np.r_[0,2:30]
 p[i]+=np.clip(w[5:],-3.,3.)*scale
 p[0]=np.clip(round(p[0]*50)/50,.32,.38)
 return s,p
def go(path,name,iters,seed,cores=3):
 import cma
 es=cma.CMAEvolutionStrategy(np.zeros(34),.43,dict(seed=seed,popsize=14,verbose=-9))
 track=[]
 with Pool(cores,initializer=tr.init,initargs=(path,))as pool:
  for i in range(iters):
   n=3.6 if i<18 else 4.3
   cases=[(n,0,1.,0)] if i%2==0 else [(n,4,.89,seed+i)]
   if i>15 and i%4==0:cases.append((n,5,.83,seed*2+i))
   pop=es.ask();a=pool.map(fast,[(*plan(w),*c) for w in pop+[es.mean.copy()]for c in cases],chunksize=1)
   out=[]
   for j,w in enumerate(pop+[es.mean.copy()]):
    row=a[j*len(cases):(j+1)*len(cases)]
    sc=np.mean([score(z,n)+.2*z['sat']+4*z['p99']+.6*max(0,4-z['lift'])for z in row])
    s,p=plan(w);out.append(dict(stand=s,parameters=p,iteration=i,x=w,score=sc,results=row))
   es.tell(pop,[z['score']for z in out[:-1]])
   top=min(out,key=lambda a:a['score'])
   track.extend([top,out[-1]]);save(D/(name+'.json'),track)
   z=top['results'][0]
   print(i,round(top['score'],3),np.round(top['stand'],1),*[round(z[k],3)for k in ('t','speed','lift','peak','p99','rms','yaw','sat')],flush=True)
if __name__=='__main__':go(P4 if sys.argv[1]=='free'else rocker,sys.argv[1],int(sys.argv[2]),int(sys.argv[3]))
