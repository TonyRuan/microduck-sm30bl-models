import json,csv
from pathlib import Path
out=[]
for p in sorted(Path('cads').glob('*_cad.json')):
 v=json.loads(p.read_text())
 t,i,k,_=p.stem.split('_')
 if t not in ("new","retain"):continue
 hits={name:[j*4 for j in index] for name,index in v['hits'].items()}
 if hits:print(t,k,i,hits)
 out.append(dict(variant=t,index=int(i),case=k,hits_ms=hits,other_count=v['other'],recovery_count=v['recovery_overlap'],ground_mm=v['ground']))
assert len(out)==64,len(out)
Path('cad4.json').write_text(json.dumps(out,ensure_ascii=False,indent=2))
for k in ['fr','right']:
 for t in ['new','retain']:
  a=[x for x in out if x['variant']==t and x['case']==k]
  print(t,k,'hits',sum(bool(q['hits_ms']) for q in a),'ground_min',min(x['ground_mm']for x in a),'recovery',sum(x['recovery_count']for x in a))
