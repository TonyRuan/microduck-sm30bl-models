from pathlib import Path
import json,shutil
p=Path('P6B_FDM')
def read(x):return json.loads(Path(x).read_text())
a=read(p/'checks/plates.json')
for i in (7,8):
 k=a[i]['id'];a[i]=read('P6/probe/checks/'+k+'_seat.json');a[i]['id']=k
(p/'checks/plates.json').write_text(json.dumps(a,indent=1,ensure_ascii=False))
for f in ['plate_validation.json','changed.json']:
 if (p/'checks'/f).exists():shutil.move(p/'checks'/f,'legacy/B_'+f)
for n in ['sheet','arrange','common','slice']:
 s=Path('prod/'+n+'.py').read_text().replace("K=D.parent/'P6'","K=D.parent/'P6B_FDM'").replace('护架另计','无护架').replace('SM30BL    P6','SM30BL    P6B').replace('试装通过后补两盘 05，再打 06 – 12。','先验证颈根和双髋承力面，暂缓整机。').replace('03 – 05    先打一盘 05，配合腰梁试双髋','03 – 08    先试单髋、颈根接触位置')
 s=s.replace("assert sha(L/(k+'.3mf'))==p['sha256'] and v['sha256']==sha(D/'bed/print'/(k+'.stl'))","assert sha(L/(k+'.3mf'))==p['sha256'] and v['sha256']==sha((D/'bed/print'/(k+'_seat.stl')) if k[:2] in ('07','08') else (D.parent/'prod/bed/print'/(k+'.stl')))")
 Path('replica/'+n+'.py').write_text(s)
