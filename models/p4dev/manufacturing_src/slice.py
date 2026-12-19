from common import *
from concurrent.futures import ThreadPoolExecutor
import subprocess
wasm=Path('/tmp/microduck-slicer-cj4j/wasm')
def sliceone(k):
 bed=k[0].isdigit()
 if bed:
  pf=read(D/'bed'/f'{k}.json')['profile'];src=D/'bed/print'/(k+'.stl')
 else:
  pf=profile(k);src=out(k)
 path=E/'slicing'/(k+'.json')
 if path.is_file():
  r=read(path)
  if r['sha256']==sha(src) and r['profile']==pf and r.get('check')==3:return r
 z=subprocess.run(['node',str(D/'slice.mjs'),str(wasm/'package/dist'),str(wasm/'defs'),'frame',k,pf,str(src.parent)],capture_output=True,text=True)
 if z.returncode:
  (D/'tmp'/(k+'.log')).write_text(z.stderr[-2000:])
  print('FAIL',k,z.stderr[-400:],flush=True);raise RuntimeError(k)
 v=json.loads(z.stdout);assert v['sha256']==sha(src);write(path,v)
 print(k,pf,'mass',round(v['mass'],3),'total',round(v['total_g'],1),v['layers'],v['bounds_xy'],v['first'],v['skips'],flush=True)
 return v
def main():
 with ThreadPoolExecutor(2)as w:list(w.map(sliceone,sys.argv[1:] or (list(num)+gauge)))
if __name__=='__main__':main()
