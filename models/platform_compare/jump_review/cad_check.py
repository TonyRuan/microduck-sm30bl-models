from verify import *
from geometry import Geometry
from concurrent.futures import ProcessPoolExecutor
from compare_hops import source
def check(rate):
    g=Geometry('quad')
    p=D/'data'/f'quad_{rate}.npz'
    with np.load(p) as f:q=f['qpos']
    hits=[]
    for i,a in enumerate(q):
        z=g.check(a)
        if z:hits.append([i,z])
    report=dict(scenario=rate,poses=len(q),intersections=len(hits),examples=hits[:6])
    print(report,flush=True)
    return report
if __name__=='__main__':
    with ProcessPoolExecutor(3) as workers: save(D/'data/quad_cad.json',list(workers.map(check,[120,240,360])))
