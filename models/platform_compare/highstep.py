"""Separate exploratory test, not counted as part of the matched benchmarks."""
from bench import *
from quad.pilot import Pilot
def trial(args):
    height,period,step=args
    case=Trial(step_mm=step)
    w=World('quad',step_mm=step)
    class Higher(Pilot):pass
    Higher.lift=height*.001
    Higher.period=period
    w.ctrl_type=Higher
    r,_=run(w,case)
    return dict(lift_mm=height,period_s=period,step_mm=step,result=r)
if __name__=='__main__':
    settings=[(lift,p,h) for p in (.64,.80,.96) for lift in [6,9,12,15,18] for h in (0,6,10)]
    with ProcessPoolExecutor(max_workers=4) as pool:
        rows=list(pool.map(trial,settings))
    write(ROOT/'results/quad/highstep.json',rows)
    for item in rows:
        x=item['result']
        if x['pass_task'] and item['step_mm']>0:
            print(item['lift_mm'],item['period_s'],item['step_mm'],round(x['along_m'],2),round(x['cross_m'],3),round(x['max_rms_Nm'],3),round(x['max_limiting_pct'],2),x['outside_walk_samples'])
