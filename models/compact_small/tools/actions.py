"""Evaluate repeatable movements from a two-footed stance on the fitted robot."""
import copy
import json
import sys

import numpy as np
from scipy.spatial import ConvexHull

from reference import OUT, ROOT
from gravity import model, patches, solution, Item

sys.path.insert(0,str(ROOT/'compact_small/frame'))
from verify import items_for, Checker, motion_maps


def read(path):
    return json.loads(path.read_text())


def planted(joints,pose):
    maps=motion_maps(joints,pose)
    root=np.linalg.inv(maps['left_ankle'])
    world={name:root@matrix for name,matrix in maps.items()}
    assert np.allclose(world['right_ankle'],np.eye(4),atol=.001), 'Both feet must stay planted'
    return world


def stats(masses,joints,world,feet):
    placed=[Item(it.name,it.body,it.mass_g,(world[it.body]@np.r_[it.com_mm,1])[:3]) for it in masses]
    reframed=copy.deepcopy(joints)
    for key,j in reframed.items():
        mat=world[j['parent']]
        j['center']=(mat@np.r_[j['center'],1])[:3]
        j['axis']=mat[:3,:3]@j['axis']
    s=solution(placed,reframed,feet)
    torques=s.get('hold_Nm',{})
    s['peak_hold_Nm']=max(map(abs,torques.values()),default=None)
    return s


def main():
    layout=read(OUT/'frame/placement.json');joints=layout['joints'];p=read(OUT/'assembly/parts.json')
    stand=read(OUT/'validation/stance.json')['selected_angle_deg']
    if stand is None:raise ValueError('No qualified planted starting stance')
    actuators={'A2':(102.,.980665),'A1_limited':(96.,.784532)}
    mass={s:model(p,layout,g) for s,(g,r) in actuators.items()}
    feet=patches(p)
    items=items_for(joints);checker=Checker(joints,items)
    hulls=[it['raw'].vertices[ConvexHull(it['raw'].vertices).vertices] for it in items]
    sequences={
      '张嘴':{'mouth':24.},
      '左右转头':{'head_yaw':5.},
      '点头':{'head_pitch':8.,'neck_pitch':-2.},
      '歪头':{'head_roll':4.},
      '双腿屈伸':{'left_hip_pitch':7.,'right_hip_pitch':-7.,'left_knee':14.,'right_knee':-14.,'left_ankle':7.,'right_ankle':-7.},
    }
    result={};preview=[]
    for name,target in sequences.items():
        # Each leg bends an equal physical amount; left/right joint signs differ.
        points=[0,1,0] if name in ('张嘴','双腿屈伸') else [0,1,-1,0]
        scales=[0.]
        for a,b in zip(points,points[1:]):
            steps=max(1,int(np.ceil(abs(b-a)*max(map(abs,target.values())))))
            scales.extend(np.linspace(a,b,steps+1)[1:])
        path=[];previous=None
        for factor in scales:
            q={'left_ankle':stand,'right_ankle':-stand}
            for k,v in target.items():q[k]=q.get(k,0)+float(factor)*v
            world=planted(joints,q);collision=checker.collisions(q)
            floor=min(float(np.min(h@world[it['motion']][2,:3])+world[it['motion']][2,3]) for it,h in zip(items,hulls))
            load={label:stats(ms,joints,world,feet) for label,ms in mass.items()}
            row={'q_deg':q,'interference':collision,'lowest_mm':round(floor,3),'hip_height_mm':round(float((world[None]@np.r_[joints['left_hip_pitch']['center'],1])[2]),3),
                 'margin_mm':{k:round(float(v['margin_mm']),3) for k,v in load.items()},
                 'rated_fraction':{k:None if v['peak_hold_Nm'] is None else round(v['peak_hold_Nm']/actuators[k][1],4) for k,v in load.items()}}
            path.append(row)
        clear=all(not t['interference'] and t['lowest_mm']>=-.025 for t in path)
        margin=min(min(t['margin_mm'].values()) for t in path)
        torque=max(max(x if x is not None else 1000. for x in t['rated_fraction'].values()) for t in path)
        accepted=clear and margin>0 and torque<=1
        result[name]=dict(samples=len(path),nominal_ok=accepted,geometric_ok=clear,min_margin_mm=margin,max_rated_fraction=torque,
            hip_displacement_mm=round(max(t['hip_height_mm'] for t in path)-min(t['hip_height_mm'] for t in path),3),records=path)
        if accepted:preview.extend([t['q_deg'] for t in path])
        print(name,clear,round(margin,2),round(torque,3),result[name]['hip_displacement_mm'],next((t['interference'] for t in path if t['interference']),[]),flush=True)
    from reference import configuration_sha256
    doc=dict(configuration_sha256=configuration_sha256(p),method='Both feet planted on hard flat ground. Joint-space samples <=1 degree per step from a statically supported starting pose. Rigid geometry, each sampled posture checks sole and floor, full collisions, positive support margin and gravity torques using the specified two motor versions. No acceleration, cable flex, compliance or control dynamics.',standing_ankle_deg=stand,actions=result)
    (OUT/'validation/actions.json').write_text(json.dumps(doc,ensure_ascii=False,indent=2)+'\n')
    if preview:
        from motion_glb import export
        export(p,joints,preview,OUT/'assembly/双足动作预览.glb')


if __name__=='__main__':
    main()
