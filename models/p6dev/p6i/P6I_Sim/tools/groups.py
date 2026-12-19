"""Perturb a single motor group throughout the fall and rise. Dynamics only."""
import sys, csv
from pathlib import Path
H=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(H))
from run import cases,Pool,evaluate,np,save
from recovery import Controller
parts={'neck_pitch':[5],'head_pitch':[6],'knees':[3,13],'hips_pitch':[2,12],'ankles':[4,14]}
base=evaluate.limit
def worker(job):
 a,group,cap=job
 ratios=np.ones(15);ratios[parts[group]]=cap*.01
 evaluate.Controller=Controller
 # Only for this worker and test. The original experiment uses a scalar cap.
 evaluate.limit=lambda m,d,limit:base(m,d,limit*ratios)
 try:
  j=evaluate.run(dict(a,seat=True,tuned=True,after=16.5),None)
 finally:evaluate.limit=base
 return dict(group=group,percent=cap,tag=j['tag'],stood=int(j['getup']),retry=j['retries'],stop_Nm=j['rise']['stop_Nm'],max_deg=j['rise']['max_deg'],head_N=j['rise']['peak5_head'])
if __name__=='__main__':
 jobs=[(a,group,cap)for cap in [95,90]for group in parts for a in cases('nominal')]
 with Pool(3) as p:
  with (H/'data/group_test.csv').open('w',encoding='utf-8-sig',newline='')as f:
   for i,v in enumerate(p.imap(worker,jobs)):
    if i==0:w=csv.DictWriter(f,fieldnames=list(v));w.writeheader()
    if i%8==0:g=0
    g+=v['stood'];w.writerow(v);f.flush()
    if i%8==7:print(v['group'],v['percent'],g,flush=True)
