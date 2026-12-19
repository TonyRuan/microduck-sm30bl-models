from c_check import *
def match(k):
 a=A[k];m,p,d=setupjob(a);pi=Controller(m,d)
 for i in range(330):
  if pi.phase=='roll' and i-pi.start==46:break
  u,st=pi.act(d);step(m,p,d,u)
 else:return
 g=fwd(d.qpos[3:7]);v=pi.seq.copy();r=[]
 if g[2]<=-.07:return
 for start,mag in ((46,-3.5),(46,-5)):
  u=v.copy();u[:,8]+=np.interp(np.arange(len(v)),[start-1,start+2,start+6,start+9],[0,mag,mag,0])*RAD
  w=copy.copy(d);z,s,q=step(m,p,w,np.clip(u[46:],pi.lo,pi.hi),True)
  e=q[:,7:]/RAD;gg=gravity(s);r.append([e[:,7].min(),e[:,8].min(),e[:,8].max(),e[:,1].max(),*gg[-1,:2],max(np.convolve(z[:,6],np.ones(5)*.2,'valid')),z[:,:4].max()])
 print(k,pi.trim,round(g[2],3),np.array(r).round(2).tolist(),flush=True)
 return r
if __name__=='__main__':
 with Pool(2)as p:
  r=np.array([x for x in p.imap(match,[k for k in A if A[k]['case'] not in ('ff','prone')]) if x is not None]);print(len(r),r.min(0),r.max(0))
