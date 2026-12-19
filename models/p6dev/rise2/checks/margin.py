from smooth import *
from secondary import secondary_gaps
from collections import Counter
t=np.arange(500,931)
phi=8.25*profile(t,500,650,666,825)
psi=-3.25*profile(t,735,805,845,930)
np.savetxt("correction.csv", np.c_[t,phi,psi],header="t_ms,qpos_7_add_deg,qpos_8_add_deg_optional",comments="",fmt="%d,%.7f,%.7f")
R=[]
for i in [58,54,75,0,10]+[i for i in range(80) if i not in (58,54,75,0,10)]:
    x=source(i)[t];y=x.copy();y[:,7]+=np.radians(phi);y[:,8]+=np.radians(psi)
    z=gaps(y);s=secondary_gaps(y[(t>=760)&(t<=880)]) if i in [58,54,75,0,10] else None
    h=g.audit(y,ground=False)['hits']
    item=dict(i=i,hits={k:[j+500 for j in v]for k,v in h.items()},min_mm=z.min(),body_min=s.min() if s is not None else None,roll_min=np.degrees(y[:,8]).min(),roll_max=np.degrees(y[:,8]).max())
    if h or s is not None:print(item,flush=True)
    R.append(item)
Path('margin.json').write_text(json.dumps(R,indent=1,default=lambda x:x.tolist()))
print('min',min(r['min_mm'] for r in R),'min roll',min(r['roll_min'] for r in R),'max roll',max(r['roll_max'] for r in R),'hits',sum(bool(r['hits']) for r in R))
