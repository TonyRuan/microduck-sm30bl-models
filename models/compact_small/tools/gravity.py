"""Neutral quasi-static bilateral loading and CoP from the compact geometry."""
import argparse
import copy
import json
import sys
import numpy as np
from scipy.spatial import ConvexHull
from scipy.optimize import linprog
from scipy.spatial.transform import Rotation
from reference import ROOT, OUT, mesh_part

sys.path.insert(0,str(ROOT/'work/loads'))
from static_loads import Item, G, signed_margin, subtree

def patches(items):
    out={}
    for side in ['left','right']:
        foot=next(p for p in items if p['part']==side+'_foot')
        mesh=mesh_part(foot)
        z=mesh.vertices[:,2].min()
        xy=mesh.vertices[mesh.vertices[:,2] < z+.05,:2]
        out[side]=xy[ConvexHull(xy).vertices]
    return out

def model(parts,layout,servo_g,payload=250.,fasteners_per_joint_g=14.,payload_shift_x_mm=0.):
    items=[]
    for p in parts:
        mesh=mesh_part(p)
        k=p['part'].lower()
        center=mesh.center_mass
        material=p['material'].lower()
        if k.startswith('ref_sm30bl_case'):
            mass=servo_g
            center=(np.array(p['matrix'])@np.array([0,-10,18.9,1]))[:3]
        elif k.startswith('ref_sm30bl_shaft'):
            continue # already included in the manufacturer's servo mass
        elif 'sleeve' in k and '5x3' in k:
            mass=.246 # Harwin R30-6200814 published mass, grams
        elif 'mr105' in k:
            mass=1.15
        else:
            density=(2.70 if 'alum' in material or '6061' in material else
                     7.85 if any(m in material for m in ['steel','stainless','metal','碳钢','不锈钢']) else
                     8.45 if 'brass' in material else 1.27)
            mass=abs(mesh.volume)*density/1000
        items.append(Item(p['name'],p['motion'],mass,center))
    for key,j in layout['joints'].items():
        # Nominal separate budget for screws/nuts not present as individual
        # components in the assembly. Includes the interfaces to custom links.
        for side,grams,pos in [('fixed',8.,[0,-10,24]),('moving',6.,[0,11,25])]:
            center=(np.array(j['matrix'])@np.r_[pos,1])[:3]
            items.append(Item(key+'_screws_'+side,j[side+'_motion'],grams*fasteners_per_joint_g/14.,center))
    # 28 x 58 x 90 mm fit proxy in the adjustable rear tray.
    trial_payload=np.asarray(json.loads((OUT/'tray/tray.json').read_text())['cargo_center_mm'],dtype=float)
    trial_payload[0]+=payload_shift_x_mm
    items.append(Item('electronics_allowance',None,payload,trial_payload))
    return items

def solution(items,joints,poly):
    total=sum(p.mass_g for p in items)
    com=sum((p.mass_g*p.com_mm for p in items))/total
    N=total/1000*G
    # Find a pair of CoPs at representative interior positions. Use barycentric
    # combinations of inset sole vertices if projection is near a toe/heel.
    names=['left','right']; q=[poly[s] for s in names]
    union=np.vstack(q);margin,_=signed_margin(union[ConvexHull(union).vertices],com[:2])
    if margin<0:return dict(mass_kg=total/1000,com_mm=com.tolist(),margin_mm=margin)
    cy=[p[:,1].mean() for p in q]
    f=(com[1]-cy[1])/(cy[0]-cy[1]);weight=[f,1-f]
    cop=[np.array([com[0],y]) for y in cy]
    if not all(signed_margin(p,v)[0]>=0 for p,v in zip(q,cop)):
        vertices=np.vstack(q)
        b=[1,*com[:2]]
        solve=linprog(np.zeros(len(vertices)),A_eq=np.vstack([np.ones(len(vertices)),vertices.T]),b_eq=b,bounds=(0,None))
        if not solve.success:raise ValueError(solve.message)
        weights=np.split(solve.x,[len(q[0])])
        weight=[x.sum() for x in weights];cop=[np.average(p,axis=0,weights=w) for p,w in zip(q,weights)]
    assert np.allclose(sum(w*c for w,c in zip(weight,cop)),com[:2])
    torque={}
    for name,j in joints.items():
        subset,children=subtree(items,joints,name);c=np.array(j['center'])
        result=np.zeros(3)
        for p in subset: result+=np.cross((p.com_mm-c)*.001,[0,0,-p.mass_g*.001*G])
        for i,side in enumerate(names):
            if side+'_ankle' in children: result+=np.cross((np.r_[cop[i],0]-c)*.001,[0,0,weight[i]*N])
        torque[name]=round(float(-result@j['axis']),5)
    return dict(mass_kg=round(total/1000,4),com_mm=com.round(3).tolist(),margin_mm=round(margin,3),
               forces_N=[round(float(w*N),3) for w in weight],cop_mm=np.round(cop,3).tolist(),hold_Nm=torque)

def lean(items,joints,angle):
    # Entire robot above both ankles incl. the ankle cases pitches as one
    # rigid body. Both foot bodies (moving fork and terminals) stay planted.
    c=np.array(joints['left_ankle']['center'])
    other=np.array(joints['right_ankle']['center'])
    assert np.allclose(c[[0,2]],other[[0,2]])
    r=Rotation.from_rotvec(np.radians(-angle)*np.array([0,1,0]))
    updated=copy.deepcopy(joints)
    for key, rec in updated.items():
        rec['center']=(r.apply(np.array(rec['center'])-c)+c).tolist()
        rec['axis']=r.apply(rec['axis']).tolist()
    posed=[Item(k.name,k.body,k.mass_g,k.com_mm if k.body in ('left_ankle','right_ankle')
                else c+r.apply(k.com_mm-c)) for k in items]
    return posed,updated

def main():
    args=argparse.ArgumentParser();args.add_argument('--payload',type=float,default=250);a=args.parse_args()
    layout=json.loads((OUT/'frame/placement.json').read_text())
    p=json.loads((OUT/'assembly/parts.json').read_text())
    feet=patches(p)
    data={}
    for model_id,g,rated in [('A2',102,.980665),('A1_limited',96,.784532)]:
        items=model(p,layout,g,a.payload)
        s=solution(items,layout['joints'],feet);s['rated_Nm']=rated
        if 'hold_Nm' in s:
            key=max(s['hold_Nm'],key=lambda k:abs(s['hold_Nm'][k]))
            s.update(peak_joint=key,peak_Nm=abs(s['hold_Nm'][key]),peak_rated_fraction=round(abs(s['hold_Nm'][key])/rated,3))
        scans=[]
        for angle in np.arange(0.,16.01,.5):
            moved,joints=lean(items,layout['joints'],angle)
            v=solution(moved,joints,feet)
            if 'hold_Nm' in v:
                key=max(v['hold_Nm'],key=lambda k:abs(v['hold_Nm'][k]))
                v.update(peak_joint=key, peak_Nm=abs(v['hold_Nm'][key]),
                         peak_rated_fraction=round(abs(v['hold_Nm'][key])/rated,3))
            scans.append(dict(angle_deg=float(angle),**v))
        data[model_id]={'reference_zero':s,'planted_feet_lean':scans}
    result=dict(method='Double support, hard flat ground, ideal vertical ground reactions on both planted soles; fully dense PETG 1.27g/cc, nominal vendor servo mass, modeled hardware material and 14g unmodeled fastening/wiring allowance per axis; 250 g default electronics/battery at the center of the rear tray fit proxy. No walking, heat or shock test.',payload_g=a.payload,
                payload_position_mm=items[-1].com_mm.tolist(),scenarios=data)
    (OUT/'validation/gravity.json').write_text(json.dumps(result,indent=2)+'\n')
    for model_id,r in data.items():
        print(model_id,'zero',r['reference_zero'])
        print([(p['angle_deg'],p['margin_mm'],p.get('peak_Nm')) for p in r['planted_feet_lean']])

if __name__=='__main__': main()
