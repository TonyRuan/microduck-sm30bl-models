"""Reproduce the selected walk and sensitivity tests in MuJoCo. No hardware connection."""
from drive import *
import argparse
from multiprocessing import Pool

def trial(args):
 src,style,g,n,factor,lag,seed,tag,target=args
 m=load(src,g)
 cfg=read(D/(src+'.gait.json'))
 if style=='original':cfg=dict(stand=[-12.7,-27.9,-36.9,-6.6,-.3],parameters=read(D/'tuned.json')['parameters'])
 a=run(m,cfg,n,factor,lag,seed,target/tag if tag else None,1,True)
 a.update(model=src,battery_g=g,controller=style)
 return a
def cases():
 for src in ['balance','trainer']:
  yield src,'P4',235,60,1,0,413,('walk' if src=='balance'else '')
  yield src,'original',235,20,1,0,413,''
  for w in (200,230,235,240,300):
   yield src,'P4',w,20,1,0,413,('guardwalk' if w==235 and src=='trainer'else '')
  for r,lag in [(1,4),(.85,4),(.75,6)]:
   for sd in [413,407,239]:yield src,'P4',235,20,r,lag,sd,''
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,default=D.parent/'replay');p.add_argument('--full',action='store_true');p.add_argument('--jobs',type=int,default=2)
 a=p.parse_args();a.output.mkdir(exist_ok=True,parents=True)
 task=[(*row,a.output)for row in cases()if a.full or row[-1]]
 with Pool(a.jobs)as pool:
  logs=[]
  for y in pool.imap(trial,task,chunksize=1):
   print(y['model'],y['battery_g'],y['pass'],*[round(y[j],4)for j in ['duration','dx','dy','yaw_deg','p99','peak','sat_pct','alternations']],flush=True)
   logs.append(y)
 save(a.output/'walk_tests.json',logs)
