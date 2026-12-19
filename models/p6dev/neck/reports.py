from ranges import *
import csv
setup()
bounds=[(-54,16),(-52,52),(-8,5),(-6,8),(1,29)]
full=json.loads((D/'head_ranges.json').read_text())
assert len(full)==5
details=[];rows=[]
for z,(lo,hi) in zip(full,bounds):
 j=g.joints.index(z['axis'])
 for prev in z['near']:
  a,b=prev['pair']
  if a.split('/')[0]==b.split('/')[0]and a.split('/')[-1].endswith('shaft') or a.endswith('REF_SM30BL_case') and b.endswith('shaft'):continue
  i,k=map(g.names.index,[a,b])
  if (a.split('/')[0]==b.split('/')[0] and a.split('/')[0] in g.joints) or 'moving_hardware' in a+b:continue
  r=pair(j,i,k,lo,hi,eps=.002)
  details.append(dict(joint=g.joints[j],lo=lo,hi=hi,base=prev,suggestion=r))
  rows.append([g.joints[j],a,b,round(z['lo'],3),round(z['hi'],3),round(prev['closest_mm'],5),lo,hi,round(r['closest_mm'],5),round(r['lower_mm'],5)])
  print(*rows[-1])
dump(D/'candidate_limits.json',details)
with (D/'clearances.csv').open('w',encoding='utf-8-sig',newline='')as f:
 writer=csv.writer(f);writer.writerow(['关节','部件一','部件二','原行程下限 °','原行程上限 °','原行程采样最小 mm','建议试验下限 °','建议试验上限 °','试验行程采样最小 mm','试验行程保守下界 mm']);writer.writerows(rows)
# Additional proof for the shell in the P5 historical interval
for low,hi,tag in [(-55,16,'neck16'),(-55,17,'neck17')]:
 z=[]
 for k in ['neck_pitch/rear_plugs','neck_pitch/F01_fixed_saddle','neck_pitch/REF_SM30BL_case','neck_pitch/fixed_hardware']:
  i='body_R'
  z.append(pair(5,g.names.index(i),g.names.index(k),low,hi,eps=.001))
 dump(D/(tag+'.json'),z)
