from pathlib import Path
import json,subprocess,sys,hashlib,concurrent.futures as cf
H=Path(__file__).resolve().parent; engine=Path('/tmp/microduck-slicer-cj4j/wasm')
def mass(a):
 p=Path(a).resolve()
 out=H/'work/tmp'/(p.stem+'_'+hashlib.sha256(p.read_bytes()).hexdigest()[:10]+'.json')
 if not out.exists():
  profile='thin15' if 'body' in str(p) else 'flat25' if 'face' in str(p) else 'shell12'
  txt=subprocess.check_output(['node',H/'work/slice.mjs',engine/'package/dist',engine/'defs','frame',p.stem,profile,p.parent],text=True)
  out.write_text(txt)
 data=json.loads(out.read_text())
 print(p.name,round(data['mass'],3),round(data['total_g'],3),data['skips'],flush=True)
if __name__=='__main__':
 with cf.ThreadPoolExecutor(2) as pool:list(pool.map(mass,sys.argv[1:]))
