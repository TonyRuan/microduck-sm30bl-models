from model import *
import subprocess,time
wasm=Path('/tmp/microduck-slicer-cj4j/wasm')
for tag in ('edge26_66','edge26_71'):
 folder=D/'trials'/tag
 for p in range(150):
  if (folder/'body_L.json').is_file():break
  time.sleep(1)
 else:raise RuntimeError('trials absent')
 out=subprocess.run(['node',str(D.parents[1]/'work/slice.mjs'),str(wasm/'package/dist'),str(wasm/'defs'),'frame','body_L','thin15',str(folder/'print')],capture_output=True,text=True)
 r=json.loads(out.stdout);print(tag,r['mass'],r['skips'],flush=True);save(folder/'slice.json',r)
 from guard import audit
 z=audit('body_L',tag);print(z,flush=True);save(folder/'visibility.json',z)
