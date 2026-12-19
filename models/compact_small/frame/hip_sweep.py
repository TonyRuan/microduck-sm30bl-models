"""Diagnostic isolated and matched-pose tests on the hip-yaw carriers against the complete robot."""
from layout import OUT,ROOT,read,dump
from verify import Checker,items_for,true_neutral
from replay import pose_list
import numpy as np

def check(names):
    state=read(OUT/'placement.json');j=state['joints'];pieces=items_for(j)
    c=Checker(j,pieces);names=set(names);ind=c.indices
    c.indices=np.array([(a,b) for a,b in ind if c.items[a]['name'] in names or c.items[b]['name'] in names])
    neutral=true_neutral(c);print('neutral',neutral,flush=True);hits={}
    prior=read(ROOT/'compact/outputs/frame/motion-check.json')['isolated']
    for key,s in prior.items():
        lo,hi=[s[a]['last_clear_test_deg'] for a in ['-1','1']]
        matched={}
        for angle in range(lo,hi+1):
            for pair in c.collisions({key:angle}):
                matched.setdefault(' | '.join(pair),[]).append(angle)
        if matched:hits[key]=matched;print(key,[(a,min(b),max(b)) for a,b in matched.items()],flush=True)
    before=read(OUT/'replay-baseline.json');coupled=[]
    for amp,tests in pose_list(j).items():
        for i,p in enumerate(tests):
            if before[amp][i]:continue
            if pairs:=c.collisions(p):coupled.append(dict(amplitude=amp,id=i,pairs=pairs,pose=p))
    dump(OUT/'hip-envelope-check.json',dict(neutral=neutral,isolated=hits,previously_clear_now_contact=coupled))
    print('prior-clear losses',len(coupled),flush=True)
if __name__=='__main__':check(['left_yaw_roll','right_yaw_roll'])
