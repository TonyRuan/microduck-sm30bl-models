from assemble import *
D=assembly()
soft=pick('softpick','q118')
def option(key):
 s=pick('softpick',key);return D['profiles']+np.vstack((np.zeros((1,15)),s-D['swing']))[None,:,:]
def check(a):
 m,p,d=setupjob(a);step(m,p,d,D['back']);g=fwd(d.qpos[3:7]);j=int(np.searchsorted([.164,.25,.325,.343],-g[2]))
 step(m,p,d,D['profiles'][j,:65])
 z=[]
 for u in models:
  w=copy.copy(d);t,y,_=step(m,p,w,u[j,65:111]);v=gravity(y)
  z.append([int(v[-1,0]<-.86),max(np.convolve(t[:,6],np.ones(5)*.2,'valid')),max(t[:,3]),max(t[:,8]),max(np.convolve(t[:,4:8].sum(1),np.ones(5)*.2,'valid'))])
 return np.array(z)
opts=['old','q118','q42','q114','q51'];models=[option(k)for k in opts]
if __name__=='__main__':
 with Pool(4)as p:y=np.array(p.map(check,[dict(case='back')]+[a for a in dev()if a['case']=='back']))
 for i,k in enumerate(opts):
  print(k,y[0,i].round(1),y[:,i].mean(0).round(1),int(y[:,i,0].sum()),sum(y[:,i,2]>.01))
