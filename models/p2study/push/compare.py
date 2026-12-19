from ballistic import *
for k in ['p120','repeat','spring','final','finalspring','final120']:
 for mode in ['hold','linear']:
  p=D/(k+'_'+mode+'.json')
  if not p.exists():continue
  a=json.load(open(p));e=a['jump']
  print(k,mode,*[round(e[j],3)for j in ['rise_mm','clearance_mm','flight_ms','takeoff_m_s']],a['other_contacts'],round(a['out_deg'],3),round(a['end_tilt_deg'],2),[a['axes'][x+'_ankle']['sat_ms']for x in ['left','right']],[a['axes'][x+'_knee']['sat_ms']for x in ['left','right']],round(a['speed_rad_s'],3),round(a['drive_speed_rad_s'],3),round(a['kg'],5))
