from core import *
from multiprocessing import Pool
from drive import run
def check(job):
 g,ratio,lag,n=job
 x=run(load('balance',g),read(D/'simulation/balance.gait.json'),n=n,ratio=ratio,lag=lag,seed=650,start=True,record=D/'tests/walk' if n==60 else None)
 x.update(g=g,ratio=ratio,lag=lag,duration=n)
 print(job,x['pass'],x.get('sat_ms'),x.get('dx'),flush=True)
 return x
if __name__=='__main__':
 with Pool(3)as p:
  z=p.map(check,[(235,1,0,60)]+[(a,1,0,14)for a in [200,230,240,300]]+[(235,r,l,14)for r in (1.,.95,.90)for l in [2,4,6]])
 save(D/'tests/walking.json',z)
