from pathlib import Path
import json, numpy as np
d=Path(__file__).resolve().parent
for file in ['sensitivity.json','jitter.json','ten_jitter.json']:
 if not (d/file).exists():continue
 vals=json.loads((d/file).read_text());print(file)
 rows={}
 for r in vals:
  assert r['duration']==20.
  rows.setdefault(r['name'],[]).append([r['saved_g'],r['ak']['p99'],r['p99'],r['ak']['rms'],r['sat'],r['dx'],r['neck_p99'],r['requested_peak'],r['ak']['sat']])
 for name,lines in rows.items():
  a=np.array(lines)
  print(name,len(lines),np.round(a.mean(axis=0),5),'improved samples',sum((a[:,1]<np.array(rows['stock'])[:,1]).astype(int)))
