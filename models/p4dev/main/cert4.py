from pathlib import Path
import sys
from multiprocessing import Pool
K=Path(__file__).resolve().parents[1]/'MicroDuck_SM30BL_P4'
sys.path.insert(0,str(K/'geom'));sys.path.insert(1,'../../p3train/geom')
from certify import *
def init():
 global g
 g=Guard(K/'simulation/trainer.xml')
def job(j):
 k=certify(g,j)
 dump(Path(f'cert_{j}.json'),k)
 return k
if __name__=='__main__':
 with Pool(6,initializer=init)as p: out=p.map(job,[0,10,1,11,2,12,3,13,4,14,5,6,7,8,9],chunksize=1)
 init()
 for m in ['trainer','balance']:
  h=g if m=='trainer' else Guard(K/'simulation/balance.xml')
  for name,idx,v,f in h.raw:
   _,j,a,b=g.raw[g.names.index(name)]
   assert j==idx and np.array_equal(v,a)and np.array_equal(f,b)
  cert=[json.loads(Path(f'cert_{j}.json').read_text())for j in range(15)]
  for row in cert:row['uncertain']=[z for z in row['uncertain']if set(z[0])<=set(h.names)]
  dump(D/(m+'_intervals.json'),dict(sig=h.sig,surface_sig=h.surface_sig,intervals=cert))
