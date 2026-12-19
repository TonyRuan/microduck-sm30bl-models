"""After choosing 9 mm/0.80 s on edge=0.50 m, vary the edge relative to the stride. The controller never reads the edge."""
from bench import *
from quad.pilot import Pilot
from geometry import Geometry
class HigherReference(Pilot):
    lift=.009
    period=.8
def trial(arg):
    height,where,changed,kind=arg
    w=World(kind,step_mm=height,edge=where)
    if changed:w.ctrl_type=HigherReference
    case=Trial(step_mm=height)
    sample=abs(where-.50)<1.e-6
    p=ROOT/'results/quad'/f'raised_{height}.npz' if changed and sample else None
    r,_=run(w,case,p)
    r['edge']=where;r['changed']=changed;r['fit_location']=sample
    if p:
        g=Geometry('quad')
        with np.load(p) as f:
            r['mesh_frames']=len(f['qpos'])
            r['mesh_frames_with_contact']=sum(bool(g.check(q)) for q in f['qpos'])
            r['last_x_by_foot_m']=f['feet'][-1,:,0].tolist()
    return r
if __name__=='__main__':
    pairs=[(h,x,c,k) for h in (6,10) for k,c in [('quad',False),('quad',True),('biped',False)] for x in (.50,.434,.462,.479,.489,.512,.521,.539,.566)]
    with ProcessPoolExecutor(max_workers=4) as pool: rows=list(pool.map(trial,pairs))
    write(ROOT/'results/edge_transfer.json',rows)
    for h in (6,10):
        for k,c in [('quad',False),('quad',True),('biped',False)]:
            rs=[r for r in rows if h==r['config']['step_mm'] and r['changed']==c and r['kind']==k]
            print(k,h,c,'other edges',sum(r['pass_task'] for r in rs[1:]),'/ 8','at fit location',rs[0]['pass_task'],rs[0].get('mesh_frames_with_contact'),rs[0].get('last_x_by_foot_m'))
