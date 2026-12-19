"""Validate the 36-port sequence against the two connected subassemblies at each step."""
from pathlib import Path
import csv
import json

HERE=Path(__file__).resolve().parent
rows=json.loads((HERE/'bolt_access.json').read_text())
options={}
for row in rows:
    options.setdefault((row['joint'],row['receiver']),[]).append(row)
assert len(options)==36
order=[
 ('head_pitch','head_pitch_yaw'),('head_yaw','head_pitch_yaw'),
 ('head_yaw','head_yaw_roll'),('head_roll','head_yaw_roll'),
 ('mouth','head_carrier'),('head_roll','head_carrier'),('mouth','lower_bill'),
 ('head_pitch','neck_rear'),('neck_pitch','neck_rear'),
 ('head_pitch','neck_front'),('neck_pitch','neck_front')]
for side in ('left','right'):
    order.extend((side+'_'+axis,side+'_'+link) for axis,link in [
        ('knee','shin'),('ankle','shin'),('knee','thigh'),('hip_pitch','thigh'),
        ('hip_roll','roll_pitch'),('hip_roll','yaw_roll'),('hip_yaw','yaw_roll'),
        ('hip_pitch','roll_pitch'),('ankle','foot')])
order.extend([('left_hip_yaw','trunk'),('right_hip_yaw','trunk'),('left_hip_yaw','body_L'),
              ('right_hip_yaw','body_R'),('neck_pitch','trunk'),('head_roll','head_R'),('mouth','head_L')])
assert set(order)==set(options)
assemblies={name:{name} for pair in order for name in pair}
report=[]
for seq,(joint,part) in enumerate(order,1):
    selected=assemblies[joint]|assemblies[part]
    conflicts=[];long=[]
    for row in options[(joint,part)]:
        for key in ('driver','shank_slide','long_head_entry'):
            for name in row[key]:
                body=name.removeprefix('skin/').split('/')[0]
                if body in selected:
                    (long if key=='long_head_entry' else conflicts).append([row['hole'],name,key])
    for key in selected:assemblies[key]=selected
    if conflicts:print('Conflict',joint,part,conflicts)
    if long:print('Limited long path',joint,part,long)
    report.append(dict(seq=seq,joint=joint,port=row['port'],receiver=part,fasteners=len(options[(joint,part)]),test_15mm=conflicts,projection_120mm=long))
assert len({tuple(sorted(k)) for k in assemblies.values()})==1
assert all(not r['test_15mm'] for r in report)
(HERE/'order.json').write_text(json.dumps(report,indent=2)+'\n')
with (HERE.parent/'接口装配次序.csv').open('w',encoding='utf-8-sig',newline='') as f:
    writer=csv.writer(f);writer.writerow(['序号','关节','接口','接收件','M3×8 低圆头数','注意'])
    for r in report:
        writer.writerow([r['seq'],r['joint'],r['port'],r['receiver'],r['fasteners'],
                         '侧向就位螺钉，再用短工具' if r['projection_120mm'] else ''])
