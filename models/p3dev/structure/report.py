from support import *
from functional import *
import csv
folder=D/'accepted'
j=load(folder/'assembly.json')
assert len(j['steps'])==37 and len(j['bolts'])==152
assert sum(z['poses'] for z in j['steps'])==52787 and max(z['peak_mm3']for z in j['steps'])<1e-4
assert {(x['step'],x['hole'])for x in j['bolts']if x.get('side')}=={(14,3),(14,4),(23,3),(23,4)}
assert not any(any(x.get(y) for y in ['head','shaft','driver','driver_40','shaft_extended','head_extended','shaft_head_axis'])or(x.get('long_approach') and not x.get('side'))for x in j['bolts'])
for s in ('left','right'):
 d=load(folder/f'{s}_local.json')
 for n in ['foot','shin']:
  assert d[n+'_cad']==j['sources'][s+'_'+n]
  assert d[n+'_print']==sha((B/'m0/print' if n=='foot'else D/'m27_x0/print')/f'{s}_{n}.stl')
for n,h in j['sources'].items():
 fs=list((D.parent/'MicroDuck_SM30BL_P3/simulation/assets').rglob(n+'.stl'))
 if fs:assert h in [sha(f)for f in fs],n
lines=[['侧','体素边长 mm','工况代号','X mm','Y 朝外 mm','前向力 N','向外力 N','竖向力 N','单独俯仰力矩 N mm','P1 等效功 N mm','P2 等效功 N mm','P3 等效功 N mm','P2/P1 刚度比','P3/P1 刚度比','P3/P2 刚度比']]
arr=[]
for side,dx in itertools.product(['left','right'],[1.4,1.8]):
 f=folder/f"shin_{dx}.json" if side=='left'else folder/f"right_reflected_{dx}.json"
 s=load(f)
 if side=='left':
  s['P2']=load(B/'accepted'/f'shin_{dx}.json')['B10']
  s['P3']=s.pop('current')if 'current'in s else s['P3']
  s['retained_stiffness_all_P2']=eigh(s['P2']['stiffness'],s['P1']['stiffness'])[0]
  s['patches']=dict(zip(['center','heel','toe','inside','outside','inner_toe','outer_toe'],s['patches'])) if isinstance(s['patches'],list)else s['patches']
  dump(f,s)
 A=[s[q]for q in ('P1','P2','P3')]
 for a,p in zip(A,[P,baseline,D/'m27_x0']):assert a['sha256' if side=='left'else 'right_sha256']==sha(p/f'{side}_shin.stl')
 values=[tests(q,h)for q,h in zip(A,[40.047952,31.5,31.5])]
 for k,(pos,force) in cases().items():
  w=np.array([v[k]['work_Nmm']for v in values])
  ratios=[w[0]/w[1],w[0]/w[2],w[1]/w[2]]
  row=['左'if side=='left'else'右',dx,k,*pos,*force[:3],force[4]if len(force)==6 else 0,*w,*ratios]
  lines.append(row)
  arr.append((k,*ratios))
 print(side,dx,'P2',eigh(A[1]['stiffness'],A[0]['stiffness'])[0][0],'P3',eigh(A[2]['stiffness'],A[0]['stiffness'])[0][0])
with open(folder/'刚度对照.csv','w',encoding='utf-8-sig',newline='')as fp:csv.writer(fp).writerows(lines)
for k in cases():
 a=np.array([t[1:]for t in arr if t[0]==k]);print(k,a.min(0).round(5),a.max(0).round(5))
