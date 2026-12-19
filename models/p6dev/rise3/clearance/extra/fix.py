from scan import *
def fix(q,g,t):
 if t==67 and g[2]<0:return [(1,-3)]
 if t==74 and .10<g[2]<.25 and q[8]>9.5*RAD and q[9]<-3.5*RAD:return [(2,-6)]
 return []
def test(k):
 a=A[k];m,p,d=setupjob(a);pi=Controller(m,d);Q=[];Z=[]
 for t in range(925):
  i=t-pi.start
  if pi.phase=="roll" and not pi.retries:
   for j,mag in fix(d.qpos,fwd(d.qpos[3:7]),i):
    print(k,'t',t,i,j,mag,flush=True)
    pi.seq[:,j]+=np.interp(np.arange(len(pi.seq)),[i-1,i+1,i+6,i+10],[0,mag,mag,0])*RAD
  u,st=pi.act(d);z,s,q=step(m,p,d,[u],True);Q.extend(q);Z.extend(z)
  if pi.phase=="hold" and i>=100:break
  if pi.abort:break
 q=np.array(Q);z=np.array(Z);np.savez('check2/'+k+'.npz',qpos=q);h=q[5800:6400,8]/RAD
 print(k,pi.phase,pi.retries,t,round(h.max(),3),round(z[5800:6400,:4].max(),2),round(max(np.convolve(z[5700:7000,6],np.ones(5)*.2,'valid')),1),flush=True)
if __name__=='__main__':
 Path('check2').mkdir(exist_ok=True)
 with Pool(2)as p:p.map(test,['fl2','fl5','back2'])
