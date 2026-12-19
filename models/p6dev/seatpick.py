from pathlib import Path
import sys
sys.path.insert(0,'P6/geom')
from cadcheck import *
from multiprocessing import Pool
def init():
 global g
 g=Guard(Path('P6/simulation/seat.xml'))
def f(p):
 a=np.load(p)['qpos'];j=json.loads(p.with_suffix('.json').read_text());r=g.audit(a[j['turn_start']*20:j['rise_start']*20],ground=False)
 print(p.stem,r['clashes'],list(r['hits'])[:2],flush=True)
if __name__=='__main__':
 with Pool(4,initializer=init)as pool:pool.map(f,list(Path('testseat').glob('*.npz')))
