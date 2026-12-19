from scan import *
def options(k):
 i=67 if k=='fl2'else 74;dd,pi0=track(k,i);m,p=plant(A[k]);j=1 if i==67 else 2
 mags=[-1.5,-2,-2.5,-3.5,-5,-6,-7,-8,-9] if i==67 else [-4,-5,-7,-8,-9,-10,-11,-12]
 for mag in mags:
  pi=copy.deepcopy(pi0);d=copy.copy(dd)
  pi.seq[:,j]+=np.interp(np.arange(len(pi.seq)),[i-1,i+1,i+6,i+10],[0,mag,mag,0])*RAD
  Q=[];Z=[]
  for t in range(225+i,925):
   u,st=pi.act(d);z,s,q=step(m,p,d,[u],True);Q.extend(q);Z.extend(z)
   if pi.phase=='hold'and pi.t-pi.start>60:break
   if pi.abort:break
  q=np.array(Q);z=np.array(Z);h=q[:400,8]/RAD
  print(k,mag,pi.phase,pi.retries,t,round(h.max(),3),round(z[:,:4].max(),2),round(max(np.convolve(z[:,6],np.ones(5)*.2,'valid')),1),flush=True)
  if pi.phase=='hold':np.savez('tryout/'+k+'_'+str(abs(mag))+'.npz',qpos=q)
if __name__=='__main__':
 Path('tryout').mkdir(exist_ok=True)
 with Pool(2)as p:p.map(options,['fl2','fl5'])
