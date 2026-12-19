import sys
from pathlib import Path
from multiprocessing import Pool
K=Path(__file__).resolve().parent/'P6'
sys.path.insert(0,str(K/'geom'));sys.path.insert(1,str(K.parent.parent/'p3train/geom'))
from certify import *
def init():
 global g
 g=Guard(K/'simulation/balance.xml',exact=True)
def job(j):return certify(g,j)
if __name__=='__main__':
 with Pool(4,initializer=init)as pool:cert=pool.map(job,range(15),chunksize=1)
 init()
 dump(K/'geom/balance_intervals.json',dict(sig=g.sig,surface_sig=g.surface_sig,intervals=cert))
