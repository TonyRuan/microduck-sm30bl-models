from pathlib import Path
import csv, hashlib,json,shutil,sys,os
D=Path(__file__).resolve().parent
R=D.parents[1];old=R/'p3dev/MicroDuck_SM30BL_P3'
K=D.parent/'manufacturing';src=D.parent/'MicroDuck_SM30BL_P4'
P=src/'print';G=src/'gauges';L=K/'plates';E=K/'checks'
for p in [L,E,E/'slicing',D/'bed/print',D/'tmp']:p.mkdir(parents=True,exist_ok=True)
def read(p):return json.loads(p.read_text())
def write(p,data):p.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False,default=lambda v:v.tolist())+'\n')
def table(p):return list(csv.reader(p.open(encoding='utf-8-sig')))
def csvfile(p,data):
 with p.open('w',encoding='utf-8-sig',newline='') as f:csv.writer(f).writerows(data)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def copy(a,b):
 b.parent.mkdir(exist_ok=True,parents=True);shutil.copyfile(a,b)
num={Path(row[0]).stem:int(row[1]) for row in table(old/'打印件清单.csv')[1:]if row[0].startswith('print/')}
gauge=['FIT_coupon','G1_ear_spacing','G2_horn_PCD']
pf={r['type']:e['profile'] for e in read(old/'checks/plates.json') for r in e['objects']}
def profile(k):return pf[k]
def out(k):return (G if k in gauge else P)/(k+'.stl')
assert set(num)=={f.stem for f in P.glob('*.stl')}
assert set(gauge)=={f.stem for f in G.glob('*.stl')}
if __name__=='__main__':
 for k in list(num)+gauge:
  fp=out(k)
  if sha(fp)==sha(old/fp.relative_to(src)):q=old/'checks/slicing'/f'{k}.json'
  elif k=='rear_tray':q=D.parent/'battery/slicing.json'
  else:q=D.parent/'structure/final/checks'/f'{k}_slice.json'
  d=read(q);assert d['sha256']==sha(fp) and d['profile']==profile(k)
  copy(q,E/'slicing'/f'{k}.json')
 for e in read(old/'checks/plates.json'):copy(old/'checks/slicing'/(e['id']+'.json'),E/'slicing'/(e['id']+'.json'))
