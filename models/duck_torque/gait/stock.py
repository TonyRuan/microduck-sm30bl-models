"""Do not assume that experimental cuts in load-bearing printed parts are necessary."""
import sys
from posture import gen,BASE,D
sys.path.insert(0,str(D.parent/'run'))
from walk import evaluate,save,PPO,TRAIN
if __name__=='__main__':
    policy=PPO.load(D.parent/'run/policy.zip',device='cpu')
    res=[]
    for name,tag in [('baseline','stock'),('one_face_head','head')]:
        path=gen(10,BASE.with_name(name+'.xml'),tag)
        for ratio in (1.,.9):
            r=evaluate(agent=policy,scene=path,box=path.with_suffix('.json'),ratio=ratio,seconds=20)
            r['case']=tag
            print(tag,ratio,r['seconds'],r['detail'],r['dx_m'],r['dy_m'],r['forward'],r['any_axis_hit_pct'],[r['axes'][k]['hit_pct'] for k in ['left_knee','right_knee','left_ankle','right_ankle']],flush=True)
            res.append(r)
    save(D.parent/'run/results/stock_untrimmed.json',res)
