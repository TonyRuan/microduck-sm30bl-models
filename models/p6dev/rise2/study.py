from engine import *
def stats(job):
 a=job;k=a['case'];m,p,d=setupjob(a);i=routes[k]['turn_start'];r=routes[k]['rise_start'];u=bank[k]
 t,s,_=step(m,p,d,u);g=gravity(s)
 return dict(tag=a['tag'],case=k,split=a['split'],entry=g[99],pre=g[i-1],after=g[r-1],actual=bool(a['getup']),ready=bool(g[i-1,0]>.54 or i==r),turned=bool(g[r-1,0]<-.56),result=g[-1],over=t[2000:,:4].max(),other=t[2000:,3].max(),head=max(np.convolve(t[2000:,6],np.ones(5)*.2,'valid')),ratio=a['ratio'],mu=a['mu'],lag=a['lag'])
if __name__=='__main__':
 with Pool(5)as pool:a=pool.map(stats,dev(),chunksize=1)
 save(root/'diag.json',a)
 for k in POSES:
  v=[x for x in a if x['case']==k];print(k,*(sum(x[key]for x in v)for key in ['ready','turned','actual']))
