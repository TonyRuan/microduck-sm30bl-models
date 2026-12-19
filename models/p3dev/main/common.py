from pathlib import Path
import csv, hashlib,json,shutil,sys,os
D=Path(__file__).resolve().parent
R=D.parents[1]
A=R/'agile_hardware'
F=R/'form15'
B=R/'balance15/study'
T=R/'fit_42'
K=D.parent/'MicroDuck_SM30BL_P3'
P=K/'print';G=K/'gauges';L=K/'plates';S=K/'simulation';E=K/'checks'
for p in [P,G,L,S,E,E/'slicing',D/'bed/print',D/'tmp']:p.mkdir(parents=True,exist_ok=True)
def read(p):return json.loads(p.read_text())
def write(p,data):p.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False,default=lambda v:v.tolist())+'\n')
def table(p):return list(csv.reader(p.open(encoding='utf-8-sig')))
def csvfile(p,data):
 with p.open('w',encoding='utf-8-sig',newline='') as f:csv.writer(f).writerows(data)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def copy(a,b):
 b.parent.mkdir(exist_ok=True,parents=True);shutil.copyfile(a,b)
rows={Path(z[0]).stem:z for z in table(A/'kit/打印件清单.csv')[1:]if int(z[1])}
num={k:int(v[1]) for k,v in rows.items()}
gauge=['FIT_coupon','G1_ear_spacing','G2_horn_PCD']
def profile(k):
 if k in gauge:return "fit35"
 if k.startswith("body_"):return "thin15"
 a=rows[k];return {('4','25%'):'flat25',('4','15%'):'skin15',('2','12%'):'shell12',('5','约 66.7%'):'hip67',('5','35%'):'grid35'}[a[4],a[6]]
def source(k):
 if k=='trunk' and (D/'hip/print/trunk.stl').exists():return D/'hip/print/trunk.stl'
 if k in ['head_L','head_R']:return F/'chin/print'/(k+'.stl')
 if k in gauge:return A/'kit/gauges'/(k+'.stl')
 return A/'kit'/rows[k][0]
def out(k):return (G if k in gauge else P)/(k+'.stl')
if __name__=='__main__':
 for k in list(num)+gauge:
  s=source(k)
  if k in num and k not in ['head_L','head_R','trunk']:assert sha(s)==rows[k][9]
  copy(s,out(k))
 shutil.copytree(B/'licenses',K/'licenses',dirs_exist_ok=True)
