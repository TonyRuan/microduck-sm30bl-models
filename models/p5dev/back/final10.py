from lunge import *
def begin10():
 global source,stamp
 begin();source=pose(json.load(open('chkL.json'))[0][1])
 mj.mj_setState(E.m,E.d,E.x0,st);solve(source[:60]);stamp=current()
def finalpose(x):
 u=source.copy();arr=np.arange(len(u))
 for i,y in zip([63,66,69,72,75,78],np.asarray(x).reshape(-1,7)):
  d=np.maximum(0,1-abs(arr-i)/3.)[:,None]*RAD*y
  u[:,:7]+=d;u[:,10:15]-=d[:,:5]
 return np.clip(u,E.m.actuator_ctrlrange[:,0],E.m.actuator_ctrlrange[:,1])
def score10(x):
 u=finalpose(x)
 mj.mj_setState(E.m,E.d,stamp,st);a=solve(u[60:79],15.);p=a.max(axis=0);q=a[-1]
 if len(a)!=19:return 700,None
 loss=abs(q[8]+25)*.8+abs(q[9])*1.3+abs(q[10]-151)*.22+abs(q[16]-2.)*5
 loss+=max(0,p[0]-10)*1.5+max(0,p[1]-7.65)*6+max(0,p[3]-.18)*25+p[4]*30+a[:,2].sum()*.4
 return loss,np.r_[p[:7],p[25],q[[8,9,10,16,18,19,20,21,22]]]
if __name__=='__main__':
 rng=np.random.default_rng(253)
 std=np.tile([1.6,1.6,13,15,18,20,29],6)
 top=np.zeros((17,len(std)));top[:11,6::7]=23
 with Pool(3,initializer=begin10)as pool:
  prior=[]
  for j in range(30):
   args=generation(top,rng,std,j,60,max(.21,1.-j*.024));res=list(pool.imap(score10,args,chunksize=3))
   prior+= [(v,x,q)for x,(v,q)in zip(args,res)]
   prior=sorted(prior,key=lambda t:t[0])[:16]
   top=np.array([x for _,x,_ in prior]);v,x,q=prior[0]
   save(D/'final10.json',prior)
   print(j,round(v,2),np.round(q,3),flush=True)
