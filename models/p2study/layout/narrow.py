from geometry import *
import importlib.util,subprocess,hashlib
source=R/'form15/width/open'
sys.path.insert(0,str(source))
import make
spec=importlib.util.spec_from_file_location('opening',source/'open.py');op=importlib.util.module_from_spec(spec);spec.loader.exec_module(op)
make.D=op.D=D
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def run(d):
 f=D/('d%d_x0'%d)
 for side in ['left','right']:
  k=side+'_shin'
  make.build(d,0,side)
  op.relieve(side,f.name)
  print(k,'done',flush=True)
  src=f/'print'/(k+'.stl')
  engine=Path('/tmp/microduck-slicer-cj4j/wasm')
  trial=json.loads(subprocess.check_output(['node',str(R/'release15/slice.mjs'),str(engine/'package/dist'),str(engine/'defs'),'frame',k,'grid35',str(f/'print')]))
  assert not trial['skips'] and trial['sha256']==sha(src)
  save(str(f/(k+'_slice.json')),trial)
  v=load(f/(k+'.json'))
  v.update(mass_g=trial['mass'],mass_method='CuraEngine PETG grid35 1.27',print_sha256=sha(src))
  save(str(f/(k+'.json')),v)
  print(d,side,trial['mass'],flush=True)
if __name__=='__main__':
 for v in sys.argv[1:]:run(int(v))
