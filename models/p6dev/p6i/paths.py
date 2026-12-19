from prepare import *
from concurrent.futures import ThreadPoolExecutor
import os,subprocess,sys
wasm=Path(os.environ.get('CURA_WASM','/tmp/microduck-slicer-cj4j/wasm'))
def run(k):
 q=F/'print'/(k+'.stl');target=F/'slicing'/(k+'.json');r=read(B/'slicing'/(k+'.json'))
 if target.exists()and read(target)['sha256']==sha(q):return
 a=subprocess.run(['node',str(D/'extrusion.mjs'),str(wasm/'package/dist'),str(wasm/'defs'),'frame',k,r['profile'],str(q.parent)],capture_output=True,text=True)
 if a.returncode:raise RuntimeError(k+a.stderr[-650:])
 t=json.loads(a.stdout)
 assert t['sha256']==sha(q)and r['settings']==t['settings']and not t['skips']
 print(k,round(t['mass'],4),'prior',round(r['mass'],4),'pos',str(t['moments']['centroid_mm'])[:55],'offset',t['moments']['boundErr'],flush=True)
 save(target,t)
if __name__=='__main__':
 keys=sys.argv[1:] or [p.stem for p in sorted((F/'print').glob('*.stl')) if p.stem not in ['left_thigh','right_thigh','left_shin','right_shin']]
 with ThreadPoolExecutor(3)as ex:list(ex.map(run,keys))
