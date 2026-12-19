import json,csv,re,hashlib,math
from pathlib import Path
D=Path(__file__).resolve().parent;O=D/'guide';F=D.parents[1]/'fit_42'
def read(p):return json.loads(Path(p).read_text())
def csvin(p):return list(csv.reader(p.open(encoding='utf-8-sig')))
def csvout(k,rows):
 with (O/(k+'.csv')).open('w',encoding='utf-8-sig',newline='') as out:csv.writer(out).writerows(rows)
def vec(v):return ' '.join(f'{a:+.5f}'if abs(a)>1e-5 else '0' for a in v)
def cv(k):return {5:6,6:5,310:'31A',370:37}.get(k,k)
r=read('bridged.json');rr=dict(bolts=[],steps=[])
steps={e['seq']:e for e in (r['steps']+rr['steps'])}
bolts={(e['seq'],e['hole']):e for e in (r['bolts']+rr['bolts'])}
paths={}
for k in (30,31):
 p=read(f'path{k}.json');e=p.pop('step');e['step']=k;assert steps[k]==e;paths[k]=p
 for v in read(f'fast{k}.json'):v['step']=k;assert bolts[(k,v['hole'])]==v
steps=list(steps.values());bolts=list(bolts.values())
for v in steps+bolts:
 b=v.pop('seq')
 assert v['step']==cv(b)
assert len(steps)==37 and len(bolts)==152 and sum(v.get('cover',False)for v in bolts)==8
assert not any(v.get(k) for v in bolts for k in ('head','shaft','driver','driver_40','shaft_head_axis','shaft_extended','head_extended'))
assert sum(bool(v.get('long_approach'))for v in bolts)==sum(bool(v.get('side'))for v in bolts)==4
N=sum(v['poses']for v in steps);peak=max(v['peak_mm3']for v in steps);print(N,peak)
check=read('match.json');assert len(check)==27 and all(x['sha256']==hashlib.sha256((D.parent/'MicroDuck_SM30BL_P1/print'/(k+'.stl')).read_bytes()).hexdigest() for k,x in check.items())
data=dict(units='mm, degrees, mm^3',samples=N,largest_single_overlap_mm3=peak,cutoff_mm3=.0001,steps=steps,bolts=bolts,trunk_paths_back_side_up_mm=paths,mouth=read('mouth.json'),sampled_local_gaps=read('local_gaps.json'),bridge_local_reliefs={k:read(Path('bridges')/(k+'.json')) for k in ['left_roll_pitch','right_roll_pitch','head_yaw_roll']},sweep_non_mating_sample_mm_0_15_to_10_then_0_4={**read('sweep.json'),**read('sweep2.json')},printing=check)
(O/'checks.json').write_text(json.dumps(data,indent=2)+'\n')
csvout('合拢检查',[['步骤','随动子件','固定子件','已装端口螺钉','参数上限 mm','参数最大步距 mm','采样数','单对最大交叠 mm³','超过 0.0001 mm³']]+[[e[k]for k in ('step','moving_components','fixed_components','already_installed_bolts','end_mm','step_mm','poses','peak_mm3')]+['是' if e['peak_mm3']>.0001 else '否']for e in steps])
a=csvin(F/'print/接口装配次序.csv')[:39]
a[0][6]='装入方向 XYZ（随动组相对固定组，直线为单位向量）'
a[0].append('视频起始 分秒')
b={}
j=0
for row in a[1:]:
 idx=row[0];joint=row[3];port=row[4]
 if port:
  t=b.setdefault(joint,{})
  assert port not in t
  t[port]=str(idx)+' '+row[2]
 if idx in ('18','27'):row[6]='向上并回正，见 hips.md'
 elif idx in ('30','31'):
  row[6]='前左下分三段' if idx=='30' else '前右下分三段'
  row[7]='保持朝向，依次移动至 hips.md 中的四个位置'
 elif idx!='11':row[6]=vec([-float(s) for s in row[6].split()])
 if idx=='37':row[7]='另锁 4 颗 M3×8 低圆头到两半头壳的短铜嵌件中';row[3]='head_L + head_R'
 if idx=='6':row[7]='影片固定下喙模组，承架组前移。也可固定承架组，下喙模组从前向后移入'
 if idx=='31A':row[7]='托架预置 4 枚 M3 螺母，先加载荷，再推入并托住'
 for m in (8,9):row[m]=row[m].replace('cargo_and_nuts','样块及四螺母').replace('tray_bolts','四颗托架螺钉')
 tm=3.5*j;row.append(('%02d分%04.1f秒'%(tm//60,tm%60))if idx!='11' else '并入第10步')
 if idx!='11':j+=1
assert j==37 and len(b)==15
csvout('装配顺序',[row[:1]+row[2:]for row in a])
r=[['模组','F01 盘侧正视图右 fixed+','F01 盘侧正视图左 fixed-','F02 顶部 moving','端口预置普通M3','安装耳及从动轴普通M3','普通 M3 小计']]
for k,v in b.items():r.append([k]+[v.get(a,'留空')for a in ('fixed+','fixed-','moving')]+[len(v)*4,5,5+len(v)*4])
assert sum(a[-1] for a in r[1:])==219
csvout('预装螺母',r)
knee=csvin(F/'print/膝部侧向送钉.csv');knee[0][4]='侧向送入单位向量（沿此方向送至孔口）'
for row in knee[1:]:row[4]=vec([-float(s)for s in row[4].split()])
csvout('膝部侧向送钉',knee)
