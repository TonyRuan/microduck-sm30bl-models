from optimize import *
import subprocess,shutil
def slice_try(dest):
 k=read(dest/'spec.json')['k'];f=dest/(k+'.stl')
 shutil.copyfile(dest/'print.stl',f)
 orig=read(old.parent/'P6G_FDM/checks/slicing'/(k+'.json'))
 wasm=Path('/tmp/microduck-slicer-cj4j/wasm')
 out=subprocess.run(['node',str(here.parent/'work/slice.mjs'),str(wasm/'package/dist'),str(wasm/'defs'),'frame',k,orig['profile'],str(f.parent)],capture_output=True,text=True)
 if out.returncode:raise RuntimeError(k+out.stderr[-380:])
 r=json.loads(out.stdout);assert sha(f)==r['sha256'] and r['settings']==orig['settings']
 f.unlink()
 put(dest/'slice.json',r)
 print(dest.name,r['mass'],orig['mass']-r['mass'],flush=True)
if __name__=='__main__':
 for tag in sys.argv[1:]:slice_try(here/'trial'/tag)
