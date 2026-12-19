from needle import *
def reset8():
 global state,baseu
 start8();baseu=action8(json.load(open('needle.json'))[0][1])
 mj.mj_setState(E.m,E.d,E.x0,st);solve(baseu[:66]);state=current()
def terminal(x):
 q=baseu.copy();i=np.arange(len(q))
 for center,y in zip([69,72,75,78,81,86],np.array(x).reshape(-1,5)):
  d=np.maximum(0,1.-abs(i-center)/(3. if center<81 else 5.))[:,None]*RAD*y
  q[:,2:7]+=d;q[:,12:15]-=d[:,:3]
 return np.clip(q,E.m.actuator_ctrlrange[:,0],E.m.actuator_ctrlrange[:,1])
def score_end(x):
 u=terminal(x)
 mj.mj_setState(E.m,E.d,state,st)
 v=solve(u[66:104]);p=v.max(axis=0);q=v[-1]
 err=abs(q[8]+12.7)+abs(q[9])*2+abs(q[16])*6+abs(q[12])*15+abs(q[10]-203.3)*.25
 motion=abs(v[-8:,8]+12.7).mean()*.35
 value=err+motion+p[4]*50+max(0,p[3]-.17)*28+max(0,p[0]-8.)*2+max(0,p[1]-7.65)*12+max(0,p[5]-480)*.035
 return value,np.r_[p[:7],q[[8,9,10,16]]]
if __name__=='__main__':
 rng=np.random.default_rng(639)
 std=np.tile([11,10,19,19,19],6)
 top=np.zeros((14,len(std)));top[5:,2::5]=12
 with Pool(3,initializer=reset8)as pool:
  prior=[]
  for j in range(14):
   args=generation(top,rng,std,j,57,max(.22,1.-j*.05))
   res=list(pool.imap(score_end,args,chunksize=2))
   prior+= [(v,x,q)for x,(v,q)in zip(args,res)]
   prior=sorted(prior,key=lambda t:t[0])[:14]
   top=np.array([x for _,x,_ in prior]);v,x,q=prior[0]
   save(D/'catch8.json',prior)
   print(j,round(v,2),np.round(q,3),flush=True)
