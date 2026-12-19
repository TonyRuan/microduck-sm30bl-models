"""Full uninterrupted replay with the same metrics as P5. No hardware interfaces."""
from pathlib import Path
import sys
here=Path(__file__).resolve().parent
pkg=here.parent/'p5dev/MicroDuck_P5'
sys.path.insert(0,str(pkg))
import evaluate
from core import *
import front_policy
from multiprocessing import Pool
def runfile(f):
 c='ff' if f.name.startswith('ff') else 'prone'
 class Trial:
  def __init__(self,m):
   self.commands=np.load(pkg/'verified'/(c+'.npz'))['ctrl'][100:].copy()
   pos=48 if c=='prone'else 34
   self.commands[pos:pos+85]=np.load(f)
   self.i=0
  def reset(self,d):self.i=0
  def act(self,d):
   u=self.commands[self.i];self.i+=1;return u
 front_policy.Controller=Trial
 return evaluate.run(dict(case=c,tag=f.stem,after=5.8),here/'retest')
if __name__=='__main__':
 p=sorted(here.glob('*[0-9].npy'))
 with Pool(5)as pool:a=pool.map(runfile,p)
 for x in a:
  r=x['rise'];print(x['tag'],x['getup'],np.round([r['stop_Nm'],r['max_deg'],r['neck_ms'],r['peak5_head'],r['max_ctrl_step_deg']],4),flush=True)
 save(here/'retest/results.json',a)
