"""Post-hoc one-group resets on *failed* held-out episodes, never for policy selection."""
from evaluate import D,domain,init,evaluate,save,mp,foot
import json
GROUPS={
    'gains':['kp','kd'],
    'motor_load':['damping','frictionloss','armature'],
    'cap':['torque','per_servo'],
    'contact':['mu','tc'],
    'mass':['body','payload_g'],
    'timing':['delay','jitter'],
}
if __name__=='__main__':
    runs=json.loads((D/'held_ppo.json').read_text())
    assert foot.digest(D/'weights.npz')==runs['hash']
    jobs=[]
    for z,p in zip(runs['runs'],runs['configs']):
        if z['walking']:continue
        base=domain(p['seed'],nominal=True)
        for group,fields in GROUPS.items():
            cfg={**p,**{name:base[name] for name in fields}}
            jobs.append(('ppo',cfg,z['duration_s'],0.,None,group))
    with mp.get_context('spawn').Pool(2,initializer=init)as workers:
        rows=workers.map(evaluate,jobs,chunksize=1)
    result={k:sum(r['walking'] for r in rows if r['case']==k) for k in GROUPS}
    save(D/'diagnose.json',dict(hash=runs['hash'],nominal_variables=GROUPS,restored=result,runs=rows))
    print(result)
