from arrange import *
import re
stats=read(E/'plates.json')
actual=[];minedge=999.
for p in stats:
 k=p['id'];t=read(E/'slicing'/(k+'.json'))
 assert t['sha256']==sha(D/'bed/print'/(k+'.stl'))
 assert p['sha256']==sha(L/(k+'.3mf'))
 assert t['profile']==p['profile']
 h=np.array(t['bounds_xy']);edge=min(*h[0],*(220-h[1]))-.2
 minedge=min(minedge,edge)
 assert edge>0 and not t['skips']
 for a in p['objects']:
  assert a['sha256']==sha(out(a['type']))
 actual.append(dict(plate=k,extrusion_min_bed_edge_mm=edge,physical_gap_bbox_mm=p['gap'],layers=t['layers'],runs=p['count'],count=len(p['objects']),plate_sha256=p['sha256']))
mod=['left_roll_pitch','left_yaw_roll','right_roll_pitch','right_yaw_roll','trunk','rear_tray']
assert set(mod)=={k for k in num if sha(out(k))!=sha(old/'print'/(k+'.stl'))}
print(minedge)
write(E/'plate_validation.json',dict(method='All 3MF object triangles and winding compared with current printable STL after XY translation and optional quarter turn. 0.00005 mm absolute tolerance. Extrusion coordinate envelope shrunk by a nominal half-line width of 0.2 mm.',changes=mod,objects=sum(len(x['objects']) for x in stats),parts=sum(num.values()),gauges=len(gauge),builds=sum(x['count'] for x in stats),bed_mm=[220,220,250],min_model_gap_mm=min(x['gap'] for x in stats if x['gap']),min_nominal_extrusion_clearance_mm=minedge,beds=actual))
copy(L/'00_fit.3mf',K/'gauges/00_fit.3mf')
