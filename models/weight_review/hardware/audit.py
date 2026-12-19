"""Read-only checks on fit_42. Stdlib only. Writes two CSVs next to this script."""
from pathlib import Path
from collections import Counter, defaultdict
import json, csv, math, xml.etree.ElementTree as ET
D=Path(__file__).resolve().parent
P=D.parents[1]/'fit_42'
def read(p):
    return json.loads((P/p).read_text(encoding='utf8'))
def csvrows(p):
    with (P/p).open(encoding='utf-8-sig',newline='') as f:
        return list(csv.DictReader(f))
def write(name,header,rows):
    with (D/name).open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(header)
        for r in rows:
            writer.writerow([('%.8f'%x).rstrip('0').rstrip('.') if isinstance(x,float) else x for x in r])
def eq(a,b,eps=1e-7):
    assert abs(a-b)<eps, (a,b)
def audit():
    h=read('hardware/mass.json')
    bom={r['物料 / 零件名']:r for r in csvrows('print/整机BOM.csv')}
    routes=csvrows('print/接口装配次序.csv')
    t=read('training/model/mass_table.json')
    unit=read('print/unit_mass_g.json')
    params=read('training/model/parameters.json')
    ports=defaultdict(list)
    for row in routes:
        count=int(row['本步模组 M3×8 数量'])
        if count:
            assert count==4
            ports[row['相对固定件']].append(row['接口'])
    assert len(ports)==len(h['joints'])==15 and sum(map(len,ports.values()))==36
    for j in h['joints']:
        assert sorted(ports[j])==sorted(h['joints'][j]['ports'])
    counts=h['counts']
    assert set(counts)=={k for k,row in bom.items() if row['分类']=='紧固件' or k=='原配中心螺钉'}
    for k,num in counts.items():
        eq(num,int(bom[k]['整机数量']))
    subtotal=Counter()
    for r in t: subtotal['打印件' if r['sliced'] else r['key']]+=r['mass_g']
    for key,value in unit.items():
        matches=[r for r in t if r['sliced'] and r['key']==key]
        assert len(matches)==int(bom[key]['整机数量'])
        for r in matches:eq(r['mass_g'],value)
    assert set(unit)=={r['key'] for r in t if r['sliced']}
    for r in h['lumps']:
        ir,=[x for x in t if x['name']==r['name']]
        eq(ir['mass_g'],r['mass_g'])
    body_mass=Counter()
    for r in t:body_mass[r['body']]+=r['mass_g']
    for body,v in params['rigid_bodies'].items():eq(body_mass[body],v['mass_kg']*1000)
    # Check independent of the online simulation engine.
    for elem in ET.parse(P/'training/model/robot.xml').iter('body'):
        inertial=elem.find('inertial')
        if inertial is not None:
            eq(float(inertial.get('mass'))*1000,body_mass[elem.get('name')],1e-5)
    total=sum(subtotal.values())
    eq(total,params['total_mass_kg']*1000)
    grouped=[]
    for k,name,role in [
        ('REF_SM30BL_case','Feetech SM30BL','按裸机计，确认所购版本和随附件称量口径'),
        ('REF_SM30BL_horn','金属圆舵盘','复建体积估算，确认实际材质与盘厚'),
        ('REF_MR105ZZ','微型轴承','沿用 1.15 g 假设，参考厂牌略重'),
        ('REF_5x3p2x8_sleeve','无螺纹金属圆隔套','铝合金隔套，须验配轴承'),
        ('wires','四芯跳线','每轴 0.13 m 并含两端插壳与端子，实物改按实际长度与数量'),
        ('cargo','电池及电控','后托架载荷预算，无具体型号'),
        ('打印件','全套打印件','按旧版切片净重总计，细分见原表')]:
        qty=sum(r['sliced'] if k=='打印件' else r['key']==k for r in t)
        if name in bom: eq(qty,int(bom[name]['整机数量']))
        grouped.append([name,qty,subtotal[k]/qty if k!='打印件' else '',subtotal[k],role])
    for name,num in counts.items():
        val=h['nominal_per_piece_g'][name]
        grouped.append([name,num,val,num*val,'五金按几何和材料估算'])
    eq(sum(x[3] for x in grouped),total)
    write('parts.csv',['项目','装机数量','单件估重_g','整机估重_g','来源或核实项'],grouped)
    n=h['nominal_per_piece_g']
    items={
       '模组连接端口 36 处': {'M3×8 低圆头':144,'M3 普通六角螺母':144},
       '安装耳 15 轴': {'M3×12 沉头':60,'M3 普通六角螺母':60},
       '从动端中心锁紧 15 轴': {'M3×14 低圆头':15,'M3 小平垫':15,'M3 普通六角螺母':15},
       '从动端压盖 15 轴':{'M2×8 沉头':30,'M2 普通六角螺母':30},
       '驱动端舵盘 15 轴':{'原配中心螺钉':15,'M3×6 沉头':60},
       '驱动板接叉架 15 轴':{'M3×8 沉头':30,'M3 热熔铜螺母':30},
       '后托架':{'M3×14 低圆头':4,'M3 普通六角螺母':4},
       '可拆面板':{'M3×8 低圆头':4,'M3 短热熔铜螺母':4}}
    pieces=Counter()
    rows=[]
    for k,v in items.items():
        pieces.update(v)
        rows.append([k,sum(v.values()),sum(n[name]*num for name,num in v.items()),'、'.join(f'{name} × {num}' for name,num in v.items())])
    assert pieces==counts
    eq(sum(x[2] for x in rows),subtotal['fasteners'])
    write('fasteners.csv',['用途','数量合计','估重_g','数量构成'],rows)
    print('Total, non-printed, per port:',total,total-subtotal['打印件'],rows[0][2]/36)
    print('Idler (incl F04):',rows[2][2]+rows[3][2]+subtotal['REF_MR105ZZ']+subtotal['REF_5x3p2x8_sleeve']+unit['F04_bearing_cover']*15)
    print('Moving neck and head:',sum(body_mass[b+'_link'] for b in ('neck_pitch','head_pitch','head_yaw','head_roll','mouth')))
    print('Subtotal:',dict(subtotal))
    print('Sensitivity (changing fastener and wiring estimates only):', {k:total-h['totals_g']['combined']+v['combined'] for k,v in h['sensitivity_g'].items()})
if __name__=='__main__':audit()
