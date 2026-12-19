"""Check a double-support pose with both soles planted, including floor clearance."""
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from reference import OUT, ROOT
from assemble import glb

sys.path.insert(0,str(ROOT/'compact_small/frame'))
from verify import items_for, Checker, motion_maps


def main():
    layout=json.loads((OUT/'frame/placement.json').read_text())
    joints=layout['joints']
    ankle=np.array(joints['left_ankle']['center'])
    axes=[joints[s+'_ankle']['axis'] for s in ('left','right')]
    assert np.allclose(axes,[[0,1,0],[0,-1,0]])
    items=items_for(joints)
    checker=Checker(joints,items)
    validation=[]
    for angle in np.arange(0.,16.1,.5):
        pose={'left_ankle':angle,'right_ankle':-angle}
        overlaps=checker.collisions(pose)
        maps=motion_maps(joints,pose)
        root=np.eye(4)
        root[:3,:3]=Rotation.from_euler('y',-angle,degrees=True).as_matrix()
        root[:3,3]=ankle-root[:3,:3]@ankle
        world={key:root@stage for key,stage in maps.items()}
        for side in ['left','right']:
            assert np.allclose(world[side+'_ankle'],np.eye(4),atol=1e-6)
        ground={}
        for p in items:
            m=world[p['motion']]
            low=np.min(p['raw'].vertices@m[2,:3]+m[2,3])
            if low<-.02:ground[p['name']]=float(low)
        validation.append(dict(degrees=float(angle),overlap=overlaps,below_floor_mm=ground))
    doc=json.loads((OUT/'validation/gravity.json').read_text())
    # The first half-degree increment with >=20 mm margin and <=72% rated
    # torque in both scenarios provides an explicit static reference.
    good=[r for i,r in enumerate(validation) if all(not v['overlap'] and not v['below_floor_mm'] for v in validation[:i+1])
          and all(doc['scenarios'][s]['planted_feet_lean'][i].get('peak_rated_fraction',10)<=.72
              and doc['scenarios'][s]['planted_feet_lean'][i]['margin_mm']>=20 for s in doc['scenarios'])]
    selected=good[0]['degrees'] if good else None
    out=dict(selected_angle_deg=selected,checks=validation,step_deg=.5,min_margin_mm=20.,maximum_neutral_rated_fraction=.72,
             coordinates='Body pitches rearward about common ankle line. Left ankle q=+a, right ankle q=-a in model coordinates. Both feet flat.')
    (OUT/'validation/stance.json').write_text(json.dumps(out,indent=2)+'\n')
    if selected is None:
        print('No pose meets both static targets with a clear approach',flush=True)
        return
    body=np.eye(4)
    body[:3,:3]=Rotation.from_euler('y',-selected,degrees=True).as_matrix()
    body[:3,3]=ankle-body[:3,:3]@ankle
    parts=json.loads((OUT/'assembly/parts.json').read_text())
    for p in parts:
        if p['motion'] not in ('left_ankle','right_ankle'):
            p['matrix']=(body@np.asarray(p['matrix'])).tolist()
    glb(parts,OUT/'assembly/双足站姿.glb')
    print('Selected planted reference',selected,flush=True)


if __name__=='__main__':
    main()
