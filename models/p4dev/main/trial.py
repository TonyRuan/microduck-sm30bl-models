import sys,json
from pathlib import Path
from multiprocessing import Pool
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'MicroDuck_SM30BL_P4/simulation'))
from drive import *
def task(args):
 src,c,w,n,ratio,lag,seed,interp,start,sav=args
 m=load(src,w);cfg=read(H/(c.split(':')[0]+'.rank.json'))[int(c.split(':')[1])] if c!='p3' else dict(stand=[-12.7,-27.9,-36.9,-6.6,-.3],parameters=read(D/'tuned.json')['parameters'])
 a=run(m,cfg,n,ratio,lag,seed,OUT/sav if sav else None,interp,start)
 a.update(cfg=c,model=src,battery=w)
 return a
def show(a):
 print(a['model'],a['cfg'],a['battery'],a['ratio'],a['lag'],a['interp'],a['start'],a['pass'],*[round(a[k],4)for k in ['duration','dx','dy','yaw_deg','p99','peak','sat_pct','max_err','alternations']],flush=True)
if __name__=='__main__':
 js=[(src,c,235,8.,1,0,13,inter,start,None)for src in ('balance','trainer')for c in ['p3','free:0','free:1','free:2','coach:0','plan1:0']for inter,start in [(1,False),(1,True),(2,False)]]
 with Pool(6)as pool:
  out=[]
  for y in pool.imap(task,js,chunksize=1):
   out.append(y);show(y)
  save('screening.json',out)
