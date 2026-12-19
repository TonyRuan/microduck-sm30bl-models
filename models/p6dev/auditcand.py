import sys
sys.path.insert(0,'P6/geom')
from cadcheck import *
from multiprocessing import Pool
def init():
 global g
 g=Guard()
def f(p):
 a=np.load(p)['qpos'];r=g.audit(a[:2000]);s=g.audit(a[2000::5],ground=False)
 x=[r['clashes'],r['min_ground_mm'],s['clashes']]
 dump(p.with_suffix('.audit'),x)
 print(p.stem,*x,flush=True)
if __name__=='__main__':
 with Pool(3,initializer=init)as pool:pool.map(f,list(Path('landing').glob('*.npz')))
