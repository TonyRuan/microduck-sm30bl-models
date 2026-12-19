from pathlib import Path
import sys,time
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'checks'))
import audit as a
a.init(H.parents[1]/'P6',False)
for i in [0,1,13,26,29]+[j for j in range(32)if j not in (0,1,13,26,29)]:
 if len(sys.argv)>1 and str(i%2)!=sys.argv[1]:continue
 for t in ['new','retain']:
  files=list((H/'qlogs').glob(f'{t}_{i:02d}_*.npz'))
  for tries in range(200):
   if files:break
   time.sleep(.1)
   files=list((H/'qlogs').glob(f'{t}_{i:02d}_*.npz'))
  if not files:raise FileNotFoundError(i)
  f=files[0];out=H/'cads'/(f.stem+'_cad.json')
  if not out.exists():a.one((f,out,4,True,2.))
