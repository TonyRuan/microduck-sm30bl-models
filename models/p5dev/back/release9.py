from catch8 import *
def init9():
 global u0,state,target
 reset8()
 u0=terminal(json.load(open('catch8.json'))[0][1])
 mj.mj_setState(E.m,E.d,E.x0,st);a=solve(u0[:57]);state=current()
 target=solve(u0[57:72])
def expanded(x):
 actions=u0.copy()
 v=np.array(x).reshape(-1,12)*RAD
 actions[57:57+len(v),:7]+=v[:,:7]
 actions[57:57+len(v),10:15]+=v[:,7:]-v[:,:5]
 return np.clip(actions,E.m.actuator_ctrlrange[:,0],E.m.actuator_ctrlrange[:,1])
def trial(x):
 u=expanded(x)
 mj.mj_setState(E.m,E.d,state,st)
 a=solve(u[57:72]);p=a.max(axis=0);q=a[-1]
 if len(a)!=15:return 500,None
 z=abs(q-target[-1])
 match=z[[8,9,10,11,12,13,16,18,19,20,21,22]]@[1,2,.3,.22,3.,5.,3.,.13,.18,.06,.1,.08]
 speed=max(p[0]-9,0.)*.4+max(p[1]-7.65,0)*5
 costs=match*.16+p[4]*90.+a[:,2].sum()*.8+max(0,p[25]-86.035)*70+max(0,p[3]-.18)*15+speed
 return costs,np.r_[p[:7],a[:,2].sum(),p[25],q[[8,9,10,16,18,19,20,21,22]]]
if __name__=='__main__':
 rng=np.random.default_rng(62889)
 std=np.tile([2,2,3,8,8,7,7,1,1,1,3,3],9)
 top=np.zeros((18,len(std)))
 with Pool(3,initializer=init9)as pool:
  prior=[]
  for j in range(46):
   args=generation(top,rng,std,j,74,max(.15,.8-j*.014))
   res=list(pool.imap(trial,args,chunksize=3))
   prior+= [(v,x,q)for x,(v,q)in zip(args,res)]
   prior=sorted(prior,key=lambda t:t[0])[:17]
   top=np.array([x for _,x,_ in prior]);v,x,q=prior[0]
   save(D/'release9.json',prior)
   print(j,round(v,2),np.round(q,3),flush=True)
