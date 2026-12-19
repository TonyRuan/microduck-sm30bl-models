from extract import *
import subprocess
def run(keys):
 for k in keys:
  a=assess(k,1.05,True)
  b=assess(k,1.2,True)
  if k in ('P6D','P6B'):continue
  p=D/(k+'.stl')
  f=D/(k+'_sliced.json')
  H=D.parents[1]/'light'
  engine=Path('/tmp/microduck-slicer-cj4j/wasm')
  if not f.exists() or json.loads(f.read_text())['sha256']!=hashlib.sha256(p.read_bytes()).hexdigest():
   f.write_text(subprocess.check_output(['node',H/'work/slice.mjs',engine/'package/dist',engine/'defs','frame',k,'shell12',D],text=True))
  res=json.loads(f.read_text())
  print(k,'mass',res['mass'],res['total_g'],'skips',res['skips'],flush=True)
if __name__=='__main__':run(sys.argv[1:])
