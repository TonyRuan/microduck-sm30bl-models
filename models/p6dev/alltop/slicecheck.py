from pathlib import Path
import json,hashlib,subprocess,sys,shutil
from concurrent.futures import ThreadPoolExecutor
H=Path(__file__).resolve().parent;P=H.parent
B=P/'topo/strong/P6F_FDM'
wasm=Path('/tmp/microduck-slicer-cj4j/wasm')
read=lambda p:json.loads(p.read_text())
sha=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
def data(f):
 k=f.stem;orig=read(B/'checks/slicing'/(k+'.json'));dig=sha(f)
 dest=H/'slices'/dig[:16]/(k+'.json');dest.parent.mkdir(exist_ok=True,parents=True)
 if not dest.is_file():
  out=subprocess.run(['node',str(H/'work/slice.mjs'),str(wasm/'package/dist'),str(wasm/'defs'),'frame',k,orig['profile'],str(f.parent)],capture_output=True,text=True)
  if out.returncode:raise RuntimeError(k+out.stderr[-380:])
  r=json.loads(out.stdout)
  assert r['sha256']==dig and r['settings']==orig['settings']
  dest.write_text(json.dumps(r,ensure_ascii=False,indent=2))
 r=read(dest)
 print(f.parent.parent.name,k,round(r['mass'],4),'save',round(orig['mass']-r['mass'],4),round(100-100*r['mass']/orig['mass'],1),'%',r['skips'],flush=True)
 return r
if __name__=='__main__':
 paths=[H/f for f in (sys.argv[1:] or ['leg','core','neck','joint'])]
 paths=[p for f in paths for p in sorted((f/'print').glob('*.stl'))]
 with ThreadPoolExecutor(3)as pool:list(pool.map(data,paths))
