from validate import *
from multiprocessing import Pool
def runone(a):return simulate(**a)
if __name__=='__main__':
 jobs=[dict(side=s,ic=s,random=k+97531)for s in ['back','prone']for k in range(32)]
 jobs+=[dict(side=s,ic=s,dt=.0005)for s in ('prone','back')]
 jobs+=[dict(side=s,ic=s,settle=t)for s in ('prone','back')for t in (1.98,2.02,2.1,2.5)]
 jobs+=[dict(side=s,ic=i)for s,i in [('prone','ff'),('back','fb'),('back','fr'),('back','fl')]]
 with Pool(6)as pool:out=list(pool.imap(runone,jobs))
 save('stress.json',out)
 for s in ('prone','back'):
  print(s,sum(a['ok'] for a in out if a['side']==s and a['seed']))
 print([(a['side'],a['initial'],a['step'],a['settle'],a['ok'])for a in out[64:]])
