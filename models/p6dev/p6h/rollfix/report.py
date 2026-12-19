from pathlib import Path
import json,numpy as np
for tag in ['nominal','fresh','unseen']:
 t=sum([json.loads(f.read_text())for f in Path('.').glob(tag+'?.json')],[])
 for a in sorted(set(v['angle']for v in t)):
  r=[v for v in t if v['angle']==a];q=np.array([[z['peak5_head'],z['peak_stop'],z['rms'],z['neck_rms']]for z in r]);print(tag,a,len(r),sum(z['success']for z in r),'max',q.max(0).round(3),'avg',q.mean(0).round(3))
