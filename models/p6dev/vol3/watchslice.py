from slicer import *
import time
from threading import Lock
def scan():
 return [f for g in ['core','limbs','skin','upper'] for f in sorted((H/g/'print').glob('*.stl')) if (B/'print'/f.name).exists()]
def cache(f):
 t=H/'slices'/sha(f)[:16]/(f.stem+'.json')
 return t.is_file()
def check(f):
 try:
  digest=sha(f);r=data(f);assert digest==r['sha256']
  return True
 except Exception as e:print('retry',f,repr(e),flush=True);return False
if __name__=='__main__':
 end=time.time()+1100
 while time.time()<end and not (H/'finished').is_file():
  a=scan()
  todo=[f for f in a if not cache(f)]
  if not todo:time.sleep(4);continue
  with ThreadPoolExecutor(2)as pool:list(pool.map(check,todo))
  time.sleep(1)
