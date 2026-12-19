from pathlib import Path
import csv
P=Path(__file__).resolve().parents[1]/'print'
bom=list(csv.reader((P/'整机BOM.csv').open(encoding='utf-8-sig')))
idx={r[1]:i for i,r in enumerate(bom)}
def make(n):
    L,R,waist,extra=[(1,0,0,0),(0,1,0,0),(1,1,1,0),(1,1,1,2)][n]
    qty=2*(L+R)+extra
    return {**{i:qty for i in range(1,5)},idx['trunk']:waist,idx['left_yaw_roll']:L,idx['right_yaw_roll']:R,idx['left_roll_pitch']:L,idx['right_roll_pitch']:R,
        **{i:qty for i in range(33,40)},40:4*(3*(L+R)+2*waist+extra),
        41:4*qty,42:4*qty,43:2*qty,44:2*qty,45:5*qty+20*(L+R)+8*extra,46:2*qty,47:2*qty}
plans=[make(n) for n in range(4)]
rows=[['类别','名称','规格或文件','单位','只测左 16–18','只测右 25–27','双侧含腰梁','双侧含腰梁和俯仰','注意']]
for i in sorted(plans[0]):
 r=bom[i]
 note={39:'只计从动端，暂不计后托架',40:'各接口四颗，不含外壳、后托和大腿',45:'包含偏航两侧、横滚一侧、所有活动端及俯仰一侧预放的端口螺母',33:'与单轴图示版本核对',34:'先核对自带配件',35:'先核对自带配件',idx['trunk']:'先左腿，后右腿'}.get(i,'')
 rows.append([r[0],r[1],r[2],r[5],*(v[i] for v in plans),note])
assert [sum(v[i] for i in v if i<30) for v in plans]==[10,10,21,29]
with (P/'双髋试装清单.csv').open('w',encoding='utf-8-sig',newline='') as f:csv.writer(f).writerows(rows)
