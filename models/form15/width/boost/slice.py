from make import *
import subprocess,os
wasm=Path(os.environ.get('WASM','/tmp/microduck-slicer-cj4j/wasm'))
def main(d,ax):
 p=D/label(d,ax)
 mass={}
 for side in ['left','right']:
  name=side+'_shin'
  s=subprocess.check_output(['node',str(D/'slice.mjs'),str(wasm/'package/dist'),str(wasm/'defs'),'frame',name,'grid35',str(p)])
  record=json.loads(s)
  cfg=load(p/(name+'.json'))
  assert hashlib.sha256((p/'print'/(name+'.stl')).read_bytes()).hexdigest()==record['sha256']
  mass[name]=record['mass']
  cfg.update(mass_g=record['mass'],mass_method='CuraEngine 0.2 mm 5 walls grid35 1.27',slice=record)
  dump(p/(name+'.json'),cfg)
  print(name,p.name,record['mass'],flush=True)
 dump(p/'sliced.json',mass)
if __name__=='__main__':main(*map(float,sys.argv[1:3]))
