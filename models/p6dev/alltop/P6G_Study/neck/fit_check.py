"""Rigid kinematic spot checks for neighbouring printed links only; no full robot dynamics here."""
from report import *
from remap import dies,BooleanStation,pin
import xml.etree.ElementTree as et
def runs():
 rec=read(ROOT/'compact_small/outputs/frame/placement.json')
 joint=rec['joints']
 xml=et.parse(SIM/'simulation/seat.xml')
 def angles(j,n):
  row=xml.find(f".//joint[@name='{j}']")
  rng=np.rad2deg(np.array(row.attrib['range'].split(),float)).round(4)
  return np.linspace(*rng,n)
 def T(j,a):
  x=joint[j]
  return tm.transformations.rotation_matrix(np.radians(a),x['axis'],x['center'])
 def body(k):
  return solid(stl_world(k,D/f'print/{k}.stl'))
 cad={k:body(k)for k in parts}
 checks={};tools=dies(BooleanStation())
 for k,s in cad.items():
  old=solid(loadpart(k));crews=[]
  for p in ports(k):
   n=np.array(p['normal'])
   for h in p['holes']:
    # Compare any *additional* obstruction in existing hole and bolt/tool channel
    head=pin(1.65,np.array(h),n,-.1,3.55)
    stem=pin(3.05,np.array(h),n,3.51,120.)
    crews.append(round(((s-old)^(stem+head)).volume(),9))
  checks[k]=dict(additional_screw_corridor_obstruction_mm3=crews)
  if k in tools:checks[k].update(additional_insertion_die_obstruction_mm3=((s-old)^tools[k]).volume())
  print(k,checks[k],flush=True)
 from collections import defaultdict
 pairs=defaultdict(list)
 def inspect(k,w,d):
  a=cad[k];b=cad[w].transform(d[:3]);gap=a.min_gap(b,5.)
  vol=(a^b).volume()if gap<1e-5 else 0.
  pairs[k+'--'+w].append((gap,vol))
 for r in angles('head_roll',20):
  inspect('head_yaw_roll','head_carrier',T('head_roll',r))
 for y in angles('head_yaw',19):
  inspect('head_pitch_yaw','head_yaw_roll',T('head_yaw',y))
 for y in angles('head_yaw',5):
  for r in angles('head_roll',5):inspect('head_pitch_yaw','head_carrier',T('head_yaw',y)@T('head_roll',r))
 for p in angles('head_pitch',23):
  for w in parts[-2:]:inspect(w,'head_pitch_yaw',T('head_pitch',p))
 save(D/'fit_check.json',dict(alignment=checks,gap_limits_mm=5.,source='P6F MJCF ranges and frame placement centers',pairs={k:dict(samples=len(v),min_gap_mm=min(q[0]for q in v),max_overlap_mm3=max(q[1]for q in v))for k,v in pairs.items()}))
if __name__=='__main__':runs()
