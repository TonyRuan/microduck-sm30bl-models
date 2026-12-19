"""Re-evaluate trained checkpoints and held-out conditions without parameter tuning."""
import os
from concurrent.futures import ProcessPoolExecutor
from walk import *
out=D/'results'
def test(k):
    tag,model,settings=k
    extras={}
    if model=='old':
        model=TRAIN/'runs/pilot/policy.zip'
        extras=dict(scene=D.parents[1]/'weight_review/evaluation/one_face_keep_hips.xml',parameters=TRAIN/'learning/parameters.json',box=TRAIN/'model/walk_limits_deg.json')
    agent=PPO.load(model,device='cpu') if model else None
    r=evaluate(agent=agent,**extras,**settings)
    r['actor']=Path(model).stem if model else 'reference'
    r['policy_sha256']=sha(model) if model else None
    r['case']=tag
    a=r['axes']
    print(tag,r['seconds'],r['detail'],round(r['dx_m'],3),round(r['dy_m'],3),r['forward'],round(r['any_axis_hit_pct'],2),round(r['sum_square_Nm2'],3),*[round(a[name]['hit_pct'],2) for name in ['left_knee','right_knee','left_ankle','right_ankle']],flush=True)
    return r
def process(items,name,workers=4):
    with ProcessPoolExecutor(workers) as pool:
        rows=list(pool.map(test,items))
    save(out/(name+'.json'),rows)
if __name__=='__main__':
    if sys.argv[1]=='pilot':
        items=[(m.stem+f'_{ratio}',m,dict(seconds=20,ratio=ratio)) for m in sorted((D/'pilot').glob('ppo_*.zip')) for ratio in (1.,.9)]
        process(items,'checkpoints')
    else:
        matrix=dict(nominal={},r95={'ratio':.95},r90={'ratio':.90},r85={'ratio':.85},r80={'ratio':.80},lag5={'lag':5},lag10={'lag':10},mu50={'mu':.5},mu95={'mu':.95},combined=dict(ratio=.90,lag=5,mu=.5),start1={'dv':(.003,-.003)},start2={'dv':(-.003,.003)},start3={'dv':(.003,.003)},start4={'dv':(-.003,-.003)})
        items=[(model+'_'+name,path,dict(seconds=20,**opt)) for model,path in [('ref',None),('ppo',D/'policy.zip')] for name,opt in matrix.items()]
        if TRAIN!=D:items+=[('old_'+name,'old',dict(seconds=20,**opt)) for name,opt in matrix.items() if name in ('nominal','r90','lag5','lag10','mu50','combined')]
        process(items,'sensitivity',6)
