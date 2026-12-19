import json,sys
from pathlib import Path
D=Path(__file__).resolve().parent
T=D.parents[1]/'fit_42/training'
idx=int(sys.argv[1])
key=sys.argv[2] if len(sys.argv)>2 else 'align'
a=json.loads((D/(key+'_eval.json')).read_text())[idx][0]
p=a['parameters']
labels=json.loads((T/'learning/parameters.json').read_text())['parameter_names']
if len(p)==30:labels+=['both_roll_trim_deg','both_yaw_trim_deg','both_knee_trim_deg','both_hip_pitch_trim_deg']
assert len(p)==len(labels)
config=dict(source=a['id'],search=key,period_s=p[0],runup_s=p[1],parameters=p,parameter_names=labels)
(D.parent/'run/reference.json').write_text(json.dumps(config,indent=2)+'\n')
print(a['id'],p)
