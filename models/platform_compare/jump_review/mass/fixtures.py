"""Make temporary FDM test coupons of the simplified four-leg body shapes. No production parts."""
from pathlib import Path
import json,xml.etree.ElementTree as ET
import numpy as np
import trimesh as tm
D=Path(__file__).resolve().parent
P=D.parents[1]
r=ET.parse(P/'quad/scene.xml')
rows={}
labels={
'torso':['belly','deck','electronics_allowance','bulkhead','side_block','side_block','bulkhead','side_block','side_block'],
'FL_roll_link':['roll_span','roll_upright'],
'FL_pitch_link':['thigh_core','thigh_rib','thigh_rib'],
'FL_knee_link':['lower_core','lower_stem','foot_pad']}
out=D/'fixtures';out.mkdir(exist_ok=True)
for b,keys in labels.items():
    geoms=[g for g in r.find(f'.//body[@name="{b}"]').findall('geom') if g.get('class') not in ('detail','collision')]
    assert len(geoms)==len(keys)
    for k,g in zip(keys,geoms):
        if k=='electronics_allowance':continue
        typ=g.get('type');s=np.fromstring(g.get('size'),sep=' ')*1000
        if typ=='box':
            m=tm.creation.box(extents=sorted(s*2,reverse=True))
        elif typ=='sphere':m=tm.creation.icosphere(subdivisions=4,radius=s[0])
        else:
            assert typ=='capsule'
            m=tm.creation.capsule(radius=s[0],height=s[1]*2,count=[40,40]);m.apply_transform(tm.transformations.rotation_matrix(np.pi/2,[0,1,0]))
        m.apply_translation([0,0,-m.bounds[0,2]])
        if k not in rows:
            m.export(out/(k+'.stl'))
            rows[k]=dict(qty=0,mass_per_g=1e3*float(g.get('mass')),size_mm=m.extents.tolist(),solid_vol_cm3=m.volume*.001,body=b)
        rows[k]['qty']+=1 if b=='torso' else 4
(D/'fixtures.json').write_text(json.dumps(rows,indent=2)+'\n')
for k,d in rows.items():print(k,d['qty'],round(d['mass_per_g'],2),round(d['solid_vol_cm3']*1.27,2))
