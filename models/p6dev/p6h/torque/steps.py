"""Hold the release posture, control, load, friction, no-load speed and lag at nominal settings. Lower the shared torque cap."""
from pathlib import Path
import sys,os,argparse,json
from multiprocessing import get_context
for name in ['OMP_NUM_THREADS','VECLIB_MAXIMUM_THREADS','OPENBLAS_NUM_THREADS']:os.environ[name]='1'
def worker(item):
 model,params,folder=item
 sys.path.insert(0,str(model))
 from run import one
 return one((params,'new','derate',folder))
def main():
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('sim',type=Path);p.add_argument('--jobs',type=int,default=4)
 p.add_argument('--percent',nargs='+',type=int,default=[98,95,90,85,80]);p.add_argument('--cases',nargs='+')
 p.add_argument('--folder',type=Path)
 a=p.parse_args()
 model=a.sim.resolve();sys.path.insert(0,str(model));from run import cases,save
 d=a.folder or model/'out/derate_new';d.mkdir(parents=True,exist_ok=True)
 tags=[x['case']for x in cases('nominal')]
 if a.cases:assert all(v in tags for v in a.cases);tags=a.cases
 assert len(set(a.percent))==len(a.percent) and all(0<v<=100 for v in a.percent)
 tasks=[(model,dict(case=t,tag=t+'_'+str(percent),ratio=percent/100.),d) for percent in a.percent for t in tags]
 with get_context('spawn').Pool(a.jobs)as pool:
  rows=list(pool.imap(worker,tasks))
 save(d/'summary.json',rows)
 for percent in a.percent:
  shots=[r for r in rows if r['ratio']==percent/100.]
  print(percent,'%  getup',sum(bool(j['getup']) for j in shots),'/',len(shots),'failed',[j['case']for j in shots if not j['getup']])
if __name__=='__main__':main()
