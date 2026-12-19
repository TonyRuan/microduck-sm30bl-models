"""Audit the two convex-proxy false positives against original nonconvex geometry."""
from pathlib import Path
import json
import numpy as np
import fcl
D=Path(__file__).resolve().parent
C=D.parent/'cad_guard'
info=json.loads((C/'geometry.json').read_text())
names=[c['name'] for c in info['components']]
def mesh(label):
    i=names.index(label);f=np.load(C/'triangles.npz')
    v,t=f['v'+str(i)],f['f'+str(i)]
    a=fcl.BVHModel();a.beginModel(len(v),len(t));a.addSubModel(v,t);a.endModel()
    return fcl.CollisionObject(a),v
tray,_=mesh('rear_tray')
result={}
for s in ('left','right'):
    b,v=mesh(s+'_yaw_roll')
    j=info['joints'][s+'_hip_yaw']
    c=np.array(j['center'])
    radius=np.linalg.norm((v-c)[:,:2],axis=1).max()
    step=.1
    qs=np.arange(-10,10+.1*step,step)
    values=[]
    for q in qs:
        theta=np.radians(q)*j['axis'][2]
        r=np.array([[np.cos(theta),-np.sin(theta),0.],[np.sin(theta),np.cos(theta),0.],[0.,0.,1.]])
        b.setTransform(fcl.Transform(r,c-r@c))
        d=fcl.distance(tray,b,fcl.DistanceRequest(),fcl.DistanceResult())
        values.append(float(d))
    region=[-6,6] if s=='left' else [-6,8]
    selected=[d for q,d in zip(qs,values) if region[0]-.01<=q<=region[1]+.01]
    result[s]=dict(interval_deg=region,min_sampled_gap_mm=min(selected),radius_mm=float(radius),min_conservative_gap_mm=float(min(selected)-radius*np.radians(step*.5)),zero_mm=values[100],step_deg=step)
    print(s,result[s],[round(q,2) for q,d in zip(qs,values) if d<0][:6])
(D/'tray_clearance.json').write_text(json.dumps(result,indent=2)+'\n')
