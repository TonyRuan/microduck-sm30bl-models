"""Quasi-static support crossover, including sensitivities to support compliance and head pose."""
from compare import *
import csv
mods=components(True,True,True)+[dict(key='trunk',body='torso',xyz_mm=tm.load(D/'rails/trunk.stl').vertices)]
d=Duck(mods,xml=top/'models/rocker.xml')
out=[]
def sample(n,h,tols):
    d.pose(n=n,h=h)
    solns={v:[] for v in tols}
    for row in d.anchors():
        if abs(row[0][1])>.03:continue
        rec=d.loads(row)
        for v in tols:
            s=balance(d,rec,v,(0.,),split=True)['results'][0]
            if s['min_peak_nm'] is None: continue
            tor=s['motor_Nm']
            forces={k:0. for k in ('guard','trunk','feet','other')}
            for c in s['contacts']:
                k=c['name']
                k='feet' if k.endswith('_foot') else k if k in forces else 'other'
                forces[k]+=c['force_N'][2]
            def gap(name):return (d.pts(name)@d.rot[2]+d.offset[2]).min()
            solns[v].append(dict(n_deg=n,h_deg=h,band_mm=v,body_deg=rec['body_pitch_deg'],peak_Nm=s['min_peak_nm'],axis=s['peak_axis'],neck_Nm=tor[5],head_Nm=tor[6],**{k+'_N':f for k,f in forces.items()},bc_mm=gap('BC'),feet_mm=min(gap('skin/'+side+'_foot')for side in ['left','right']),guard_mm=gap('guard'),trunk_mm=gap('trunk'),shell_mm=min(gap('skin/head_'+k) for k in 'LR')))
    for v,items in solns.items():
        if not items:out.append(dict(n_deg=n,h_deg=h,band_mm=v,axis='no_solution'))
        else:out.append(min(items,key=lambda r:r['peak_Nm']))
for n in np.linspace(-10,-12,201):sample(round(float(n),2),0,[.02,.05,.2])
for h in [-10,-5,5,10]:
    for n in np.arange(-5,-20.01,-.25):sample(float(n),h,[.05])
with (top/'tests/transition.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=next(r.keys()for r in out if 'peak_Nm'in r));w.writeheader();w.writerows(out)
for h in [0,-10,-5,5,10]:
    for v in ([.02,.05,.2]if not h else [.05]):
        t=[a for a in out if a['h_deg']==h and a['band_mm']==v]
        g=[a for a in t if 'peak_Nm'in a]
        print(h,v,len(t),len(g))
        if not g:continue
        print('worst',max(g,key=lambda z:z['peak_Nm']))
        print('largest successive change',max(abs(b['guard_N']-a['guard_N'])for a,b in zip(g,g[1:])))
        print('handoff',next((a['n_deg'] for a in g if a['feet_N']>1),None),'..',next((a['n_deg']for a in g if a['feet_N']>1 and a['trunk_N']<1),None))
