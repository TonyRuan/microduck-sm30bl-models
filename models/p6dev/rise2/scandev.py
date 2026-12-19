import sys
from pathlib import Path
sys.path.insert(0,'../P6/geom')
from cadcheck import *
from multiprocessing import Pool
def init():
 global g
 g=Guard(Path('../P6/simulation/seat.xml'))
def one(p):
 q=np.load(p)['qpos'];z=g.audit(q[::int(sys.argv[2])],ground=False)
 return p.stem,{k:[min(h)*int(sys.argv[2]),max(h)*int(sys.argv[2]),len(h)]for k,h in z['hits'].items()}
if __name__=='__main__':
 with Pool(3,initializer=init)as pool:y=dict(pool.map(one,sorted(Path(sys.argv[1]).glob('*.npz'))))
 dump(Path(sys.argv[1])/'scan.json',y)
 from collections import Counter
 print(Counter(p for d in y.values()for p in d))
