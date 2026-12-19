from eval6 import *
import eval6 as E
def evaltraj(t):
 state,prior,stats,new=t
 a=evaluate(new,vstate if False else state,lim=10.5)
 if len(a)!=sum(int(round(x[0]))for x in new):return None
 q=a[-1];s=np.maximum(stats,a[:,:7].max(axis=0))
 if s[4]>1.0 or abs(q[9])>21 or s[5]>770 or s[6]>380:return None
 obs=q[8:].copy()
 return current(),prior+list(new),s,obs
def metric(v):
 state,pose,stats,q=v
 ang,side,z,cm,vx,vy,vz,roll,dy,dz,p,k,a,n,h=q[:15]
 penalty=.015*stats[5]+.03*stats[6]+max(0,stats[0]-7.6)*4+stats[4]*12+stats[3]*3
 return np.array([ang+dy*5.7,z+vz*55,cm+vz*45,abs(side)+abs(roll)*3,abs(ang+12.7),abs(dy),abs(k+25)*.3+abs(p+15)*.4+abs(a-12)*.3,penalty])
def sample(vals,n=45,mode=0):
 if not vals:return []
 X=np.array([metric(v)for v in vals]);a,z,c,r,A,r0,legs,P=X.T
 if mode==0:scores=np.array([.9*z+.6*c+.55*a-3*r,.6*z+.55*c+.9*a-2*r, .4*z+.6*c+1.5*a-4*r, z+.7*c+.25*a-r*2, c+.8*z+a*.1-r*5])
 else:scores=np.array([.5*z+c-A*.8-r*3-r0*5-legs*.4,c-A*.9-r*3+z*.4-r0*8-legs*.2, -A-3*r+.4*c+.6*z-legs*.8, -A-r*5-r0*9+.4*z+.4*c-legs])
 scores-=P
 ids=np.argsort(-scores,axis=1).T.ravel();chosen=[]
 centers=[]
 for i in ids:
  if i in chosen:continue
  q=vals[i][-1];center=q[[0,1,2,8,10,11,12,13,14]]/[14,7,14,2,22,27,37,18,30]
  if centers and np.min(np.linalg.norm(np.array(centers)-center,axis=1))<1.:continue
  chosen.append(i);centers.append(center)
  if len(chosen)>=n:break
 return [vals[i]for i in chosen]
def report(j,vals,tag):
 if not vals:return
 high=max(vals,key=lambda v:metric(v)[0]);best=vals[0]
 print(j,len(vals),np.round(best[3][[0,1,2,3,8,10,11,12,13,14]],1),np.round(best[2],1),'bestA',np.round(high[3][[0,1,2,3,8]],1),flush=True)
 save(D/f'{tag}{j}.json',[dict(x=x,stats=s,obs=q)for _,x,s,q in vals])
def make(old,rng,mode=0):
 r=rng.uniform
 if mode==0:
  temp=rng.integers(0,5)
  if temp<2:p,k,a,n,h=r([25,-78,-54,-50,-43],[63,34,66,14,44])
  elif temp==2:p,k,a,n,h=r([0,-25,-44,-50,-44],[62,32,64,-10,9])
  elif temp==3:p,k,a,n,h=r([-52,-80,-52,-42,-33],[63,33,64,14,44])
  else:p,k,a,n,h=r([45,-2,-54,-50,-42],[63,33,50,9,20])
 else:
  p,k,a,n,h=r([-43,-49,-8,-38,-25],[31,24,58,7,26])
  if r()<.32:p,k,a,n,h=[-28,-37,4,-8,.5]
 t=int(rng.integers(4,14))if not mode else int(rng.integers(3,10))
 return old[:3]+([[t,r(115,325),p,k,a,n,h]],)
def new(old,rng,mode,j):
 r=rng.uniform
 if j<=3:
  p,k,a,n,h=r([64,-67,-51,-46,-38],[84,18,16,13,42])
  if j==1:k=r(-72,-32)
  if j==3:k=r(-20,33)
  if j<=2 and r()<.4:a=r(-54,-41)
 elif j<6:
  p,k,a,n,h=r([26,-26,-36,-49,-43],[82,36,57,12,38])
 else:
  p,k,a,n,h=r([-46,-50,-22,-43,-41],[33,29,63,10,27])
  if r()<.3:p,k,a,n,h=-28,-37,4,-8,.5
 t=int(rng.integers(4,13)if j<6 else rng.integers(3,9))
 roll,yaw=(-4.,0.)if j<6 else (0,0)
 return old[:3]+([[t,r(160,330),p,k,a,n,h,yaw,roll]],)
if __name__=='__main__':
 rng=np.random.default_rng(3616)
 with Pool(3,initializer=restore)as pool:
  args=[(None,[],np.zeros(7),v['x'])for j in range(1,5)for v in json.load(open(f'Y{j}.json'))if v['obs'][10]>44]
  good=[a for a in pool.imap(evaltraj,args,chunksize=2)if a]
  pop=sample(good,37);report(0,pop,'Z')
  for j in range(1,11):
   mode=int(j>=6)
   args=[new(pop[rng.integers(len(pop))],rng,mode,j)for _ in range(530)]
   good=[a for a in pool.imap(evaltraj,args,chunksize=3)if a]
   pop=sample(good,40,mode=mode);report(j,pop,'Z')
   if not pop:break
