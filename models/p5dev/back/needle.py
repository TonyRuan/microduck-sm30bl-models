from boost import *
import boost as b
def start8():
 global reference,initsta
 prepare();reference=boost(json.load(open('boost.json'))[0][1])
 mj.mj_setState(E.m,E.d,E.x0,st);solve(reference[:50]);initsta=current()
def action8(x):
 q=reference.copy();i=np.arange(len(q))
 for center,y in zip([52,54,56,58,60,62,64],np.array(x).reshape(-1,6)):
  d=np.maximum(0.,1-abs(i-center)/2.)[:,None]*RAD*y
  q[:,1:7]+=d;q[:,11:15]-=d[:,:4]
 return np.clip(q,E.m.actuator_ctrlrange[:,0],E.m.actuator_ctrlrange[:,1])
def q8(x):
 q=action8(x)
 mj.mj_setState(E.m,E.d,initsta,st)
 v=solve(q[50:68]);p=v.max(axis=0);a=v[-1]
 if len(v)<18:return 150,None
 motion=abs(a[8]+60)*.65+abs(a[9])*1.8+abs(a[16]-5.)*3.+abs(a[10]-126)*.25+abs(a[19]+5)*.16
 penalty=max(p[0]-9.5,0)+10*max(p[1]-7.65,0)+12*max(p[3]-.17,0)
 v=motion+penalty+p[4]*85.+v[:,2].sum()*2.0+max(0,p[25]-86.)*20.
 return v,np.r_[p[:7],p[25],a[[8,9,10,16,18,19,20,21,22]]]
if __name__=='__main__':
 rng=np.random.default_rng(1628)
 std=np.tile([1.6,6,7,8,10,11],7)
 top=np.zeros((16,len(std)))
 with Pool(3,initializer=start8)as pool:
  prior=[]
  for j in range(54):
   args=generation(top,rng,std,j,70,max(.18,.9-j*.015))
   res=list(pool.imap(q8,args,chunksize=2))
   prior+= [(v,x,q)for x,(v,q)in zip(args,res)]
   prior=sorted(prior,key=lambda t:t[0])[:15]
   top=np.array([x for _,x,_ in prior]);v,x,q=prior[0]
   save(D/'needle.json',prior)
   print(j,round(v,2),np.round(q,3),flush=True)
