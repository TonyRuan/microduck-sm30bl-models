from common import *
from slice import wasm,subprocess,ThreadPoolExecutor
def test(q):
 k,i=q
 p=D/'tmp'/f'choice{i}'
 dst=p/(k+'_test.json')
 if not dst.exists():
  z=subprocess.run(['node',str(D/'slice.mjs'),str(wasm/'package/dist'),str(wasm/'defs'),'frame',k,profile(k),str(p)],capture_output=True,text=True)
  if z.returncode:print(k,i,z.stderr[-400:]);return
  write(dst,json.loads(z.stdout))
 t=read(dst)
 print(k,i,round(t['mass'],2),round(t['total_g'],2),t['skips'][:6],t['bounds_xy'],round(sum(v for k,v in t['first'].items()if k not in ['SKIRT','SUPPORT']),2),flush=True)
pairs=[('head_L',3),('head_R',2),('left_yaw_roll',1),('right_yaw_roll',1),('body_L',3),('body_R',3),('head_L',0),('head_R',0)]
with ThreadPoolExecutor(4)as w:list(w.map(test,pairs))
