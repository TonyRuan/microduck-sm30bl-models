import json
from pathlib import Path
def check(f):
 p=json.loads(Path(f).read_text())
 t=p['trials'];print(f,len(t),sum(x['stance_last_second']for x in t),sum(x['returned_inside_envelope']for x in t))
 for cat,row in p['summary'].items():print(cat,list(row.values()))
 for z in t:
  if z['group']=='nominal':print('N',z['case'],z['saturated_ms'],z['time_saturated_by_motor_ms']['neck_pitch'],round(z['maximum_abs_rad_s'],2),round(z['peak_ground_N']),round(z['peak_5ms_ground_N']))
  if not z['stance_last_second'] or z['mechanical_limit_over_deg']>.06: print(z['group'],z['case'],z['delay_ms']+z['wait_ms'],z['mechanical_limit_joint'],round(z['mechanical_limit_over_deg'],3),z['stance_last_second'])
check('results/tests.json')
if Path('later/tests.json').is_file():check('later/tests.json')
