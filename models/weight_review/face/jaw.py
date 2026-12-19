"""Check the moving bill through its full range against the revised plate."""
from create import *
meta=json.loads((D/'check.json').read_text())
m=tm.load_mesh(D/'face_one.stl')
m.apply_translation(meta['bed_offset'])
m.apply_transform([[0,0,1,130],[1,0,0,0],[0,1,0,0],[0,0,0,1]])
face=component(m.vertices,m.faces)
bill=tm.load_mesh(REVISIONS/'lower_bill.stl')
jaw=component(bill.vertices,bill.faces)
p=json.loads((D.parents[1]/'fit_42/training/model/parameters.json').read_text())['joints']['mouth']
point=np.array(p['anchor_CAD_mm'])
r=np.linalg.norm((bill.vertices-point)[:,[0,2]],axis=-1).max()
rows=[]
for deg in np.linspace(0,30,121):
    xf=tm.transformations.rotation_matrix(np.deg2rad(deg),[0,1,0],point)
    jaw.setTransform(fcl.Transform(xf[:3,:3].copy(),xf[:3,3].copy()))
    gap=fcl.distance(face,jaw,fcl.DistanceRequest(),fcl.DistanceResult())
    rows.append((deg,gap))
margin=float(min(t[1] for t in rows)-r*np.deg2rad(.125))
assert margin>0
result=dict(sample_step_deg=.25,max_radius_mm=float(r),min_gap_mm=min(t[1] for t in rows),lower_bound_mm=margin,gap_by_angle_mm=rows)
(D/'jaw.json').write_text(json.dumps(result,indent=2)+'\n')
print('minimum, conservative lower bound',result['min_gap_mm'],margin)
