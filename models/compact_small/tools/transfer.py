"""Bounds on quasi-static unloading while both soles stay planted at the tested stance."""
import copy,json,sys
import numpy as np
from scipy.optimize import linprog
from shapely.geometry import Polygon
from actions import OUT, read, model, patches, planted, Item
from gravity import G,subtree


def main():
    layout=read(OUT/'frame/placement.json');parts=read(OUT/'assembly/parts.json')
    ang=read(OUT/'validation/stance.json')['selected_angle_deg']
    world=planted(layout['joints'],dict(left_ankle=ang,right_ankle=-ang))
    feet=patches(parts);points=[];side=[]
    for limb in ('left','right'):
        inset=Polygon(feet[limb]).buffer(-2.,join_style=2)
        for x,y in list(inset.exterior.coords)[:-1]:
            points.append((x,y,0.));side.append(limb)
    points=np.array(points);side=np.array(side)
    res={}
    for name,g,rated in [('A2',102,.980665),('A1_limited',96,.784532)]:
        base=model(parts,layout,g);items=[Item(p.name,p.body,p.mass_g,(world[p.body]@np.r_[p.com_mm,1])[:3]) for p in base]
        mass=sum(p.mass_g for p in items);com=sum(p.mass_g*p.com_mm for p in items)/mass;weight=G*mass/1000
        torque0=[];coeff=[];names=[]
        for n,record in layout['joints'].items():
            stage=world[record['parent']];axis=stage[:3,:3]@record['axis'];c=(stage@np.r_[record['center'],1])[:3]
            sub,children=subtree(items,layout['joints'],n)
            mg=sum(np.cross((p.com_mm-c)/1000,[0,0,-p.mass_g*G/1000]) for p in sub)
            torque0.append(-mg@axis)
            coeff.append([-np.cross((pt-c)/1000,[0,0,1.])@axis if limb+'_ankle' in children else 0. for pt,limb in zip(points,side)])
            names.append(n)
        A=np.array(coeff);b=np.array(torque0);eq=np.vstack([np.ones(len(side)),points[:,:2].T])
        cases={}
        for limb in ('left','right'):
            goal=np.asarray(side==limb,dtype=float)
            r=linprog(-goal,A_eq=eq,b_eq=weight*np.r_[1,com[:2]],A_ub=np.vstack([A,-A]),b_ub=np.r_[.90*rated-b,.90*rated+b],bounds=(0,None),method='highs')
            if not r.success:cases[limb]=dict(feasible=False);continue
            torque=b+A@r.x
            cases[limb]=dict(feasible=True,fraction=round(float(goal@r.x/weight),4),share_other_foot=round(float(1-goal@r.x/weight),4),
                       peak_rated_fraction=round(float(np.max(abs(torque)))/rated,4))
        res[name]=cases
    doc=dict(method='Both feet flat at the selected stance. Reactions are nonnegative vertical normal forces located within each measured sole, inset by 2mm. Linear program maximizes one foot’s share, exactly balancing total weight and gravity moment about the ground, while keeping all 15 static joint torques <=90% rated. The result requires actively redistributed ground reactions. No sensed or dynamic transfer demonstrated.',stance_deg=ang,by_servo=res)
    (OUT/'validation/双足载荷转移.json').write_text(json.dumps(doc,ensure_ascii=False,indent=2)+'\n')
    print(res,flush=True)

if __name__=='__main__':main()
