from scan import *
variants={'fl2':[[(1,i)]for i in (-1.5,-2,-2.5,-3,-3.5,-4,-5,-6)],'fl5':[[(2,i)]for i in (-2,-4,-6,-8)]+[[(5,i)]for i in (-2,-4,-6,-8)]+[[(2,-4),(5,-3)],[(2,-6),(5,-3)],[(0,-1),(2,-4)],[(0,-1),(2,-6)]]}
def job(k):
 i=67 if k=='fl2'else 74;dd,pi=track(k,i);m,p=plant(A[k])
 for idx,fix in enumerate(variants[k]):
  d=copy.copy(dd);seq=pi.seq.copy()
  for j,mag in fix:seq[:,j]+=np.interp(np.arange(len(seq)),[i-1,i+1,i+6,i+10],[0,mag,mag,0])*RAD
  z,s,q=step(m,p,d,np.clip(seq[i:],pi.lo,pi.hi),True)
  np.savez('short/'+k+str(idx)+'.npz',qpos=q[:420])
  print(k,idx,fix,round(max(q[:,8])/RAD,2),round(z[:,:4].max(),2),round(max(np.convolve(z[:,6],np.ones(5)*.2,'valid')),1),fwd(d.qpos[3:7]).round(2),flush=True)
if __name__=='__main__':
 Path('short').mkdir(exist_ok=True)
 with Pool(2)as p:p.map(job,variants)
