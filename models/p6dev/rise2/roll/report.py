from pathlib import Path
import json,numpy as np
D=Path(__file__).resolve().parent
def read(n):return json.loads((D/(n+'.json')).read_text())
def stat(rows):
 return dict(n=len(rows),ready=sum(z['ready']for z in rows),clean=sum(z['clean']for z in rows),stop_free=sum(z['stop']<.01 for z in rows),stop_peak=max(z['stop']for z in rows),mean_head5_N=np.mean([z['head5'] for z in rows]),max_head5_N=max(z['head5']for z in rows),max_speed=max(z['speed']for z in rows),max_drive=max(z['drive']for z in rows))
r=read('fresh')
s={'training':{'baseline':stat(read('baseline')[1:]),'updated':stat(read('trained')[1:])},'new':{k:stat([z[k] for z in r])for k in ('baseline','updated')}}
(D/'summary.json').write_text(json.dumps(s,indent=2))
print(json.dumps(s,indent=1))
