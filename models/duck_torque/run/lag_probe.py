"""A fixed compensation preset study under an assumed input delay. No lookahead."""
from walk import *
import tempfile
from concurrent.futures import ProcessPoolExecutor
def run(item):
    vals,lag,ratio=item
    p=read(D/'reference.json')
    p['base']=p['source']
    p['source']='delay_probe'
    p['scale']=vals
    for i,k in zip([5,19,25],vals):p['parameters'][i]*=k
    if len(vals)>3:p['parameters'][28]=vals[3];p['parameters'][21]=vals[4]
    if len(vals)>5:p['parameters'][0]=p['period_s']=vals[5]
    with tempfile.TemporaryDirectory() as tmp:
        q=Path(tmp)/'candidate.json';save(q,p)
        agent=PPO.load(D/'policy.zip',device='cpu')
        r=evaluate(agent=agent,parameters=q,seconds=20,lag=lag,ratio=ratio)
    print(vals,lag,ratio,r['seconds'],r['detail'],round(r['dx_m'],3),round(r['dy_m'],3),r['forward'],round(r['any_axis_hit_pct'],2),round(r['sum_square_Nm2'],3),round(r['peak_yaw_deg'],2),flush=True)
    return dict(p=p,r=r)
if __name__=='__main__':
    if len(sys.argv)>1 and sys.argv[1]=='tune':
        cases=[((1.,1.,1.,k,.24,w),10,1.) for k in [-.60,-.72,-.84,-.96] for w in [.33,.334,.338,.34,.344]]
        label='delay_tune'
    elif len(sys.argv)>1 and sys.argv[1]=='period':
        cases=[((i,k,1.,-.48,.24,w),10,1.) for i,k in [(1.,1.),(.85,1.2),(1.,1.45),(.85,1.55)] for w in [.32,.3215,.324,.326,.328,.330,.334,.338,.34,.344]]
        label='delay_period'
    elif len(sys.argv)>1 and sys.argv[1]=='trim':
        cases=[((i,1.2,1.,k,g),10,1.) for i in [.65,.85] for k in [-.64,-.8,-.96,-1.12] for g in [.16,.24,.32]]
        label='delay_trim'
    elif len(sys.argv)==1:
        vals=[(i,k,1.) for i in [.65,.85,1.,1.15] for k in [.6,.8,1.,1.2]]
        vals+=[(1.,1.,x) for x in [.65,.8,.9,1.1]]
        cases=[(v,10,1.) for v in vals]
        label='delay_scan'
    else:
        vals=read(D/'results/delay_tune.json')[int(sys.argv[1])]['p']['scale']
        cases=[(vals,k,r) for k in (0,5,8,10,12,15) for r in (1.,.9)]
        label='delay_recheck'
    with ProcessPoolExecutor(8) as pool:
        res=list(pool.map(run,cases))
    save(D/'results'/(label+'.json'),res)
    if label=='delay_recheck':save(D/'delay.json',res[0]['p'])
