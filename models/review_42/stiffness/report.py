"""Tabulate all three comparable revision stages using the matched FEA results."""
from pathlib import Path
import json

from compare import HERE, UPDATE, digest


def indexed(path):
    return {(v.get('side',v.get('name')),v['pitch_mm']):v for v in json.loads(path.read_text())['trials']}


def directional(row):
    tip=row['rigid_port_axes'][0]
    return [tip['old_translation_mm'][0],tip['new_translation_mm'][0]]


def main():
    old=indexed(HERE/'no_ribs/comparison.json')
    final=indexed(HERE/'comparison.json')
    old_service=indexed(HERE/'no_ribs/service.json')
    service=indexed(HERE/'service.json')
    assert set(old)==set(final)==set(old_service)==set(service) and len(old)==4
    header=['# 躯干和髋部连接桥的结构对照','',
            '本报告按各版装配 STL 的 SHA-256 值比对。连接桥表格中的三个数依次为机械缩小版、修订让位且未加筋、修订让位并补强。位移越小表示同一方向的刚度越大。变化百分数均以机械缩小版为基准。躯干工具通道采用单独的开孔前后对照。[躯干工具通道](trunk.md) · [加筋前对照](no_ribs/README.md) · [加筋前变形集中区](no_ribs/energy.md)','',
            '在 1.05 mm 网格上，补强后 97 组原准静态载荷中的最大端口平移较机械缩小版增加约 7.0% 和 8.8%。竖向和左右向刚度损失已收窄，前后方向仍分别下降 31.1% 和 30.0%。建议先打印一对试样，在偏航接口固定时测量侧摆接口受到前后方向载荷的位移，检查卸载后的永久变形及孔周层裂，再评估实际步行耐久。','',
            '## 偏航至侧摆连接桥的同载荷位移','',
            '| 连接件、网格 | 前后向 10 N，mm | 左右向 10 N，mm | 竖向 20 N，mm |',
            '| --- | --- | --- | --- |']
    service_rows=[]
    for key in sorted(final):
        a,b=old[key],final[key]
        assert a['reference_sha256']==b['reference_sha256']
        assert b['revised_sha256']==digest(UPDATE/(b['side']+'.stl'))
        side='左' if key[0].startswith('left') else '右'
        desc=f'{side}，{key[1]:.2f} mm'
        entries=[(*directional(a),directional(b)[1])]
        for slot in (1,0):
            f=a['loads'][slot];g=b['loads'][slot]
            entries.append((f['before_mm'],f['after_mm'],g['after_mm']))
        text=[' → '.join(f'{num:.4f}' for num in v) for v in entries]
        deltas=[100*(v[0]/v[-1]-1) for v in entries]
        header.append('| '+desc+' | '+' | '.join(text)+' |')
        get=lambda case,which:case[key][which]['peak_xyz_shift_mm']['value']
        peak=[get(old_service,'before'),get(old_service,'after'),get(service,'after')]
        service_rows.append('| '+desc+' | '+' / '.join(f'{v:+.1f}%' for v in deltas)+' | '+' → '.join(f'{v:.4f}' for v in peak)+' |')
        print(desc,deltas,peak)
    rest=['','| 连接件、网格 | 补强后相对原版刚度变化，前后 / 左右 / 竖向 | 97 组原静载下峰值位移，mm |',
          '| --- | --- | --- |']+service_rows+['',
          '固定髋偏航连接面四个孔周环形区域，末端在髋侧摆连接面加载。竖向和左右向为分布载荷，前后向力作用在刚性端口中心。原有的 97 组准静态接口力与力矩以相同数值施加在每个版本上，便于比较形状对变形的影响。端口整体位移包括平移和旋转对刚体连接的贡献，无法直接从舵盘的局部净空减去这一数值。[连接桥结果](comparison.json) · [动作载荷结果](service.json)','',
          '各版本采用同相位的 1.40 和 1.05 mm 体素及线性四面体，取最大连通体。按实心、各向同性、弹性模量 1,500 MPa、泊松比 0.34 计算。实际打印填充、层间结合、孔周应力、螺栓预紧和反复落脚冲击均待实测。两档网格用来判断刚度变化趋势，无法给出断裂载荷或寿命。','',
          '在原机械工程的 CAD 环境运行以下命令。首次计算按构件顺序单独求解，旧结果仅在 STL 哈希与网格均相符时复用。','',
          '```bash','python review_42/stiffness/compare.py','python review_42/stiffness/service.py','python review_42/stiffness/report.py','```','']
    (HERE/'README.md').write_text('\n'.join(header+rest))


if __name__=='__main__':main()
