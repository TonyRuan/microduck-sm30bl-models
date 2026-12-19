from turnout import *
base=pick()
def bump(*a):return np.interp(np.arange(len(base)),a,[0,1,1,0])
def fix(v):
 u=base.copy();u[:,0:5]+=v[None,:]*bump(23,30,35,42)[:,None]*RAD
 return u
def start(a):
 k=a['case'];m,p,d=begin(a);step(m,p,d,base[:23]);return d
def prep():
 global pool0
 pool0={}
def tests(item):
 i,models=item;a=jobs[i]
 if i not in pool0:pool0[i]=start(a)
 d=pool0[i];m,p=plant(a);result=[]
 for j,u in enumerate(models):
  w=copy.copy(d);z,t,q=step(m,p,w,u[23:94],True);g=gravity(t)
  if i in (6,75,76,79):np.savez('patch/'+str(i)+'_'+str(j)+'.npz',qpos=q[80:400])
  result.append([float(g[-1,0]<-.86),g[24,0],g[32,0],max(z[:,3]),max(z[:,8]),max(np.convolve(z[:,6],np.full(5,.2),'valid'))])
 return result
if __name__=='__main__':
 Path('patch').mkdir(exist_ok=True)
 ops=[np.zeros(5)]
 for j in range(5):
  for v in ([6,12,18,-6]if j==0 else [4,8,12,-5]if j==1 else [-6,-12,-16,-21]if j==2 else [6,12,18,24]if j==3 else [20,-20]):
   a=np.zeros(5);a[j]=v;ops.append(a)
 us=[fix(v)for v in ops]
 with Pool(5,initializer=prep)as pool:y=np.array(pool.map(tests,[(i,us)for i in [6,76,75,79,15,49,33,4]],chunksize=1))
 for j,v in enumerate(ops):print(j,v.astype(int),int(y[:,j,0].sum()),np.mean(y[:,j,1:],axis=0).round(2))
 np.savez('ops',v=ops)
