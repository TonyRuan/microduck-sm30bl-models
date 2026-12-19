"""Recreate selected trial solids in project copy, refresh all independent checks."""
from verify import *
import subprocess
thresholds={1:.205,2:.036,3:.185,4:.185,'thigh':.175,'shin':.39,'foot':.15}
if __name__=='__main__':
 for n in names:
  if '--solve' in sys.argv:do(n)
  c=Candidate(n);a=c.a;t=thresholds[a.k]
  dxs[a.k]=dxs[a.k][:2]+[{1:.56,2:.54,3:.40,4:.27,'thigh':1.07,'foot':1.41,'shin':1.39}[a.k]]
  r=evaluate(c,t,3)
  assert len(r['tests'])==3 and r['min_ratio']>.95
  select(n,t)
 for script in ['opposite','localcheck','forksweep','publish']:
  subprocess.run([sys.executable,'-B',str(D/(script+'.py'))],check=True)
