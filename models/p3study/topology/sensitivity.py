"""Mass-only counterfactuals for P3, no edits to the print set or simulation release."""
import copy, json, sys, tempfile, xml.etree.ElementTree as ET
from pathlib import Path
from multiprocessing import Pool
import numpy as np
D=Path(__file__).resolve().parent
B=D.parents[1]/'p3dev'/'MicroDuck_SM30BL_P3'
S=B/'simulation'
sys.path.insert(0,str(S))
import rebuild as rb,verify as v
import mujoco as mj
old=v.read(B/'checks/mass.json')
hips={'trunk','left_yaw_roll','right_yaw_roll','left_roll_pitch','right_roll_pitch'}
joints={'F01_fixed_saddle','F02_moving_fork'}
head={'head_pitch_yaw','head_yaw_roll','head_carrier'}
group={'stock':set(),'hipframe':hips,'supports':joints,'headframe':head,'hip_and_supports':hips|joints,'all_plastic':{x['key']for x in old if x.get('sliced')}}
def evalcase(task):
    name,delay,seed,reduction=task
    a=copy.deepcopy(old)
    find=[x for x in a if x['key'] in group[name]]
    grams=sum(x['mass_g'] for x in find)
    for x in find:x['mass_g']*=(1-reduction)
    with tempfile.TemporaryDirectory() as w:
        p=Path(w)/(name+'.xml')
        tree=ET.parse(S/'balance.xml')
        rb.change(tree,a,old)
        tree.find('compiler').set('meshdir',str(S))
        tree.write(p,encoding='utf-8',xml_declaration=True)
        if name!='stock': rb.preload(p)
        m=mj.MjModel.from_xml_path(str(p))
        d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
        test=dict(name=name,delay=delay,seed=seed,group_mass_g=grams,saved_g=reduction*grams,total_g=1000*m.body_mass.sum(),com_mm=1000*d.subtree_com[1],neck_static_Nm=abs(d.qfrc_bias[11]))
        v.O=Path(w)
        result=v.run((str(p.with_suffix('')),'tuned',1.,delay,.75,0,0,2),True,20,seed)
        trace=np.load(Path(w)/(name+'_tuned.npz'))
        req=np.abs(trace['requested'])
        p99=np.quantile(req,.99,axis=0)
        test.update({k:result[k] for k in ['dx','dy','rms','sat','p99','requested_peak','ak','kn','hp','positive_work_J','alternations']})
        test['busiest']=str(trace['actuators'][p99.argmax()])
        test['neck_p99']=p99[5]
        test['duration']=float(trace['t'][-1])
        return test
if __name__=='__main__':
    batch='--batch' in sys.argv
    conditions=[(0,8765)] if not batch else [(-5,z) for z in range(1101,1109)]
    reduction=.1 if "--ten" in sys.argv else .2
    tasks=[(name,delay,seed,reduction) for delay,seed in conditions for name in group]
    with Pool(6) as pool:rows=pool.map(evalcase,tasks,chunksize=1)
    v.save(D/(('ten_' if reduction==.1 else '')+('jitter.json' if batch else 'sensitivity.json')),rows)
    for r in rows:print(r['name'],r['busiest'],*[round(float(x),5) for x in [r['saved_g'],r['p99'],r['ak']['p99'],r['neck_p99'],r['rms'],r['sat'],r['dx']]])
