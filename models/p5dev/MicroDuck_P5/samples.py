"""Reproduce three preselected successful and one failed holdout episodes with 1 ms logging for CAD audits."""
from holdout import *
import time
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--out',type=Path,default=D/'replay');a=p.parse_args()
 for x in cases():
  if x['tag'] in ('prone0_unseen','back0_unseen','right0_unseen','left1_unseen'):
   t=time.monotonic();y=run(x,a.out)
   print(y['tag'],y['getup'],round(time.monotonic()-t,3),flush=True)
