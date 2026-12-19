from study import *
import pickle
hs=pickle.load(open('hs.pkl','rb'));base=np.load('hs.npy')
def scene(i):
 a,u,x,v,w,c=hs[i];m,p=plant(a);d=mj.MjData(m);d.qpos[:]=x;d.qvel[:]=v;d.qacc_warmstart[:]=w;d.ctrl[:]=c
 return m,p,d,u
params=[(start,mag)for start in [48,49,50]for mag in [0,-1.5,-2,-2.5,-3,-4]]
def check(i):
 m,p,d,u=scene(i);z,s,q=step(m,p,d,u[46:48],True);g=fwd(d.qpos[3:7]);out=[]
 for start,mag in params:
  w=copy.copy(d);v=u.copy();v[:,8]+=np.interp(np.arange(len(u)),[start-1,start+2,start+6,start+9],[0,mag,mag,0])*RAD
  z,s,q=step(m,p,w,v[48:105],True);e=q[:,7:]/RAD
  out.append([e[:,7].min(),e[:,8].min(),e[:,8].max(),max(np.convolve(z[:,6],np.ones(5)*.2,'valid')),e[:,1].max(),z[:,:4].max(),*gravity(s)[-1],g[2],d.qpos[14]/RAD])
 return np.array(out)
if __name__=='__main__':
 ids=np.argsort(base[:,0])[:13];print(ids)
 with Pool(2)as p:
  r=np.array(p.map(check,ids)).transpose(1,0,2);np.save('headcheck.npy',r)
  for j,p in enumerate(params):
   c=r[j];print(p,c[:,0].min().round(2),c[:,1].min().round(2),c[:,3].max().round(2),c[:,4].max().round(2),c[:,5].max().round(2),c[:,6].max().round(2),c[:,6].mean().round(2))
  print(r[0,:,-2:].round(3))
