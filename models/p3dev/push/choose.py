from gate import *
import sys
for k in sys.argv[1:]:
 print(k,flush=True)
 for c in [0,1,2]:
  e=Probe(xml,bounds=xml.parent/'bounds.json',**[{},dict(ratio=.90,rpm=65.7),dict(dt=.0005)][c])
  for l in [False,True]:
   z=e.run(*cmd(k),linear=l,exact=c==0,n=3 if c==0 else 1)
   print(c,int(l),z['stable'],[(round(a['rise_mm'],2),round(a['clearance_mm'],2),a['flight_ms']) for a in z['primary']],*[round(float(z[f]),3)for f in ['max_tilt_deg','end_tilt_deg','peak_rad_s','sat_ms','other_contacts','limit_margin_deg','end_joint_speed_rad_s','end_base_rad_s']],flush=True)
