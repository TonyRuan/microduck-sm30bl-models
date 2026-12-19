from study import *
def arr(j,start,v,l=6):
 u=U['swing'].copy()
 u[:,j]+=np.interp(np.arange(len(u)),[start-1,start+2,start+l,start+l+3],[0,v,v,0])*RAD
 return u
def trial(k,us,n=48,end=96):
 m,p=plant(A[k]);dd=init(k,n);out=[]
 for u in us:
  d=copy.copy(dd);z,t,q=step(m,p,d,u[n:end],True)
  g=gravity(t)
  y=q[:,14]/RAD;r=q[:,15]/RAD
  out.append([y.min(),y.max(),r.min(),r.max(),g[-1,0],g[-1,1],z[:,:4].max(),max(np.convolve(z[:,6],np.ones(5)*.2,'valid')),z[:,8].max(),y.argmin()/20+n,q[:,8].max()/RAD])
 return np.array(out)
par=[(j,s,v)for j in [5,6,7,8] for s in (48,50,53,55)for v in (-4,-2,-1,1,2,3)]
def exp(k):
 return trial(k,[U['swing']]+[arr(*p)for p in par])
if __name__=='__main__':
 with Pool(2)as po:
  L=['fr1','fr3','left0','fl4'];r=np.array(po.map(exp,L)).transpose(1,0,2);np.save('hr.npy',r)
  print('baseline',r[0].round(2))
  for i in np.argsort(r[:,:,0].min(axis=1))[::-1][:16]:
   print(i,par[i-1],r[i,:,0].round(2),r[i,:,4].round(2),r[i,:,7].round(1),r[i,:,10].round(1))
