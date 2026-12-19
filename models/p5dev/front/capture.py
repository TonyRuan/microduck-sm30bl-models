from full import *
def train(f,c,s):
 rng=np.random.default_rng(s)
 p=read(f+'.json')
 db,U=replay(p[:9],c);d1,full=replay(p,c)
 limit=9999;cache={}
 for i in range(620):
  j=int(rng.integers(4,19))
  if j not in cache:
   d=copy.copy(db);q=full[len(U):len(U)+j];step(d,np.array(q));cache[j]=d
  d=copy.copy(cache[j])
  head=full[:len(U)+j]
  if i<90:
   target=st;nr=1
  else:
   target=make(rng.uniform([-46,-66,-33,-44,-40],[25,27,62,10,42]))
   nr=int(rng.integers(2,12))
  a,b=rng.uniform(100,340,2)
  mid=slew(d,np.tile(target,(nr,1)),a);z=step(d,mid)
  tail=slew(d,np.tile(st,(35,1)),b);z1,t=step(d,tail,True)
  e=details(d);pitch,w,h,dx,_,fh=e[:6]
  merit=(abs(pitch+12.7)+abs(w)*5+abs(h-203)*.23+np.linalg.norm(d.qvel[:3])*12+max(max(z[4],z1[4])-204,0)*.01+max(0,z[3]-7.6445,z1[3]-7.6445)*10)
  if merit<limit:
   limit=merit;A=np.vstack([head,mid,tail]);np.save('cap'+str(s)+'.npy',A)
   print(i,round(limit,2),j,nr,np.r_[a,b,target[2:7]/RAD].round(),e[:4].round(1),z[0].round(2),z1[0].round(2),flush=True)
   if merit<1.2:break
if __name__=='__main__':train(sys.argv[1],sys.argv[2],int(sys.argv[3]))
