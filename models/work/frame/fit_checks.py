"""Independently measure fastener bores on exported frame-link STLs, in world mm."""
import json
from pathlib import Path
import numpy as np
import trimesh

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'outputs'
FRAME=OUT/'frame'


def main():
    data=json.loads((FRAME/'placement.json').read_text())
    meshes={k:trimesh.load_mesh(FRAME/i['mesh']) for k,i in data['links'].items()}
    assert all(m.is_volume and len(m.split())==1 for m in meshes.values())
    matches=[]
    for name,j in data['joints'].items():
        T,center=np.array(j['matrix']),np.array(j['center'])
        x,y,z=T[:3,0],T[:3,1],T[:3,2]
        for moving in (False,True):
            if moving and name in ('left_ankle','right_ankle','mouth'):
                continue
            n=y if moving else -y
            plane=center+n*(29 if moving else 43)
            axes=np.array([plane+sx*x+sz*z for sx in (-6,6) for sz in (-6,6)])
            centers=np.concatenate([axes+n*d for d in (.2,2,4,5.0)])
            solid=np.concatenate([axes+n*5.55,axes+n*2+x*2.2,axes+n*2-x*2.2,axes+n*2+z*2.2,axes+n*2-z*2.2])
            found=[k for k,m in meshes.items() if m.contains(solid).all() and not m.contains(centers).any()]
            assert len(found)==1, (name,moving,found)
            matches.append(dict(joint=name,contact='moving' if moving else 'fixed',link=found[0]))
    assert len(matches)==27
    result=dict(valid_printable_link_solids=len(meshes),fastening_ports=len(matches),pilots_checked=4*len(matches),
                nominal_pilot_diameter_mm=4.0,nominal_pilot_depth_mm=5.2,port_pitch_mm=[12,12],
                check='For all four axes, classify solid/air on exported world-coordinate meshes at ±2.2 mm radius, along centers to 5.0 mm, and at 5.55 mm material floor.',
                matches=matches)
    (FRAME/'port-check.json').write_text(json.dumps(result,indent=2)+'\n')
    print('Validated',len(matches),'ports,',4*len(matches),'holes')

if __name__=='__main__':
    main()
