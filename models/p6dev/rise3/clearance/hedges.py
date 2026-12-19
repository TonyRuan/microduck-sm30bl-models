from testhead import *
def fullcheck(i):
 m,p,d,u=scene(i);z,s,q=step(m,p,d,u[46:48],True);g=fwd(d.qpos[3:7]);out=[]
 if g[2]<=-.01 or hs[i][0]['case']=='back':return
 for mag in [0,-3.5]:
  w=copy.copy(d);v=u.copy();v[:,8]+=np.interp(np.arange(len(u)),[47,50,54,57],[0,mag,mag,0])*RAD
  z,s,q=step(m,p,w,v[48:],True);e=q[:,7:]/RAD
  out.append([e[:,7].min(),e[:,8].min(),e[:,8].max(),max(np.convolve(z[:,6],np.ones(5)*.2,'valid')),e[:,1].max(),z[:,:4].max(),*gravity(s)[-1],g[2],d.qpos[14]/RAD])
  if mag:np.savez('tiny/'+str(i)+'.npz',qpos=q)
 print(i,hs[i][0]['tag'],np.array(out).round(2),flush=True)
 return (i,out)
if __name__=='__main__':
 Path('tiny').mkdir(exist_ok=True)
 with Pool(2)as p:
  z=[x for x in p.imap(fullcheck,range(len(hs)))if x is not None];r=np.array([x[1]for x in z]);print(len(z));print(r.min(0));print(r.max(0));print('id',[x[0]for x in z])
