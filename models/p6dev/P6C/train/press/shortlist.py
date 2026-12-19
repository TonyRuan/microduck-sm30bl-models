from gen2 import *
from assess import *
from gen2 import D
def pick2(tag):
 y=np.load('second.npz')
 x=np.vstack([y['x'],y['mean']])[tag]
 return delta+(B@x.reshape(8,5))*RAD*D
def verify(job):
 idx,short=job
 m,p,d=loadinit(idx);step(m,p,d,R0[:28]);out=[]
 for tag in short:
  b=Brace(pick2(tag));e=copy.copy(d)
  u=R0[:61].copy();u[:,2:7]+=b.delta[:61];u[:,12:15]-=b.delta[:61,:3]
  z0,t,q=step(m,p,e,u[28:61]);zz=[]
  for i in range(61,102):
   z,t,_=step(m,p,e,b.step(e,i,R0[i]));zz.append(z)
   if i==70:a=gravity(t)[0,0];v=t[0,26]
  z=np.vstack([z0,*zz]);g=gravity(t)[0]
  peak=np.convolve(z[:,6],np.full(5,.2),'valid').max()
  out.append([peak,z[:,:4].max(),z[:,8].max(),z[:,11].max(),a,v,g[0],t[0,26],g[1],z[:,10].sum(),np.abs(np.diff(u[27:],axis=0)).max()/RAD])
 return out
if __name__=='__main__':
 f=np.load('second.npz');y=f['y'];x=f['x'];s=y[:,:,0].mean(1)+.45*y[:,:,0].max(1)
 tags=np.unique(np.r_[s.argsort()[:9],np.argsort(y[:,:,1].mean(1))[:4],np.argsort(y[:,:,4].max(1))[:2],len(x),0])
 jj=[0,2,5,7,8,20,21,26,28,30,64,149,128,39,49,82,86,109,63,27,189,99]
 jj=[j for j in jj if j in inds]
 with Pool(3)as pool:
  y=np.array(pool.map(verify,[(j,tags)for j in jj],chunksize=1)).transpose(1,0,2)
  present(y,tags);np.savez('short',ids=jj,y=y,tags=tags)
