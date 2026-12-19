"""Write the frame interface and range sheet from the frozen numerical checks."""
from layout import OUT,read

def main():
    state=read(OUT/'placement.json')
    comparison=read(OUT/'range-comparison.json')['joints']
    pose=read(OUT/'matched-pose-replay.json')
    neutral=read(OUT/'neutral.json')
    ankle=read(OUT/'ankle-sweep.json')
    ports=read(OUT/'port-check.json')
    checks=ports['checks']
    good=sum(r['bores_open'] and r['material_samples']==r['expected'] for r in checks)
    step=read(OUT/'step-check.json')
    sliced=read(OUT/'print/slice_check.json')['parts']
    names=dict(hip_yaw='髋偏航',hip_roll='髋侧倾',hip_pitch='髋俯仰',knee='膝',ankle='踝',neck_pitch='颈俯仰',head_pitch='头俯仰',head_yaw='头偏航',head_roll='头侧倾',mouth='下喙')
    body=['# 专用连杆、安装面与运动限位','',
          '本版在原 MicroDuck 外形的 1.60 倍基准上重新排布 15 颗实尺寸 SM30BL。以下角度以装配图的中立姿态为零，符号沿各轴坐标系。左右腿镜像会改变部分角度的正负方向。','',
          '## 可打印件与孔位','',
          '用 `print/` 中的 STL 按原比例分别切片。文件已放平，`print/orientation.json` 记录从装配坐标到打印坐标的变换。复核装配时用 `STL/` 中的世界坐标模型，或用 `frame_links.step` 一次打开所有连杆。单件 STEP 在 `STEP/` 中。','',
          f'骨架含 {len(state["links"])} 件专用连杆。共 {ports["ports"]} 个四孔接口，{ports["holes"]} 个 M3 通孔。每孔沿轴线测 3 个截面，同时在距孔心 2.5 mm 的圆周上测八个方向、两个深度。{good}/{len(checks)} 个接口通过。合件 STEP 重新导入后获得 {step["solids"]} 个有效实体，合计实体体积 {step["total_volume_cm3"]:.1f} cm³。','',
          f'全部 {len(sliced)} 个最终打印 STL 已用 CuraEngine 实际出层并生成挤出路径，层高 0.20 mm、喷嘴 0.4 mm，支持与 brim 开启。右髋偏航连杆采用相对的平面贴床，平面接触面积约 468 mm²、打印高度 36.23 mm。该朝向已纳入导出脚本和成品 STL。实际耗材、冷却、支撑拆除和层间强度须由首件核对。','',
          '接口受夹厚度名义 3.5 mm。两脚都由短叉、轴承座、MR105ZZ、外径 5 mm 的金属轴套和 M3 锁紧螺钉组成双支承。脚壳和踝输出短叉通过四孔连接。螺钉、轴承和舵机须按整机装配说明装入。','',
          '## 单轴活动范围','',
          '在完整几何模型上，从中立位置向两个方向按 1° 步进，直到首次接触或原始机构限位。角度表示扫描中最后一个无接触的位置，单位为度。其他轴均保持在零位。','',
          '| 关节 | 1.80 倍旧版 | 1.60 倍本版 |','|---|---:|---:|']
    for k,v in comparison.items():
        side='左' if k.startswith('left_') else '右' if k.startswith('right_') else ''
        n=(k.split('_',1)[1] if side else k)
        old,new=v['prior_deg'],v['reduced_deg']
        body.append(f'| {side}{names[n]} | {old[0]:+d} 至 {old[1]:+d} | {new[0]:+d} 至 {new[1]:+d} |')
    body+=['','## 双踝与复合动作','',
           f'中立位实体布尔求交发现 {len(neutral)} 对超过 0.008 mm³ 阈值的干涉。双踝分别施加等幅反向命令，从 −12° 至 +12°，每 0.5° 一档，{ankle["poses"]} 档中检出 {len(ankle["collision_pairs"])} 档接触。','',
           '全机使用同一个随机序列，每档生成 100 个十五轴同时转动的姿态。复查比较的是同一个关节角数组。','',
           '| 各轴最大偏转 | 旧版无干涉 | 本版无干涉 | 旧版通过、本版发生接触 |','|---|---:|---:|---:|']
    for k,r in pose.items():body.append(f'| ±{k}° | {r["old_pass"]} | {r["new_pass"]} | {r["lost"]} |')
    body+=['','舵机内部支座、固定螺钉和短叉另行作模块级扫描。整机扫描使用外壳、连杆、托盘、接头、舵机壳和建模的装配五金。线束弯曲、壳体和杆件的弹性变形、足底与地面相互作用、峰值力矩及打印件实测强度见整机验证与首件计划。随机姿态的可行率不能直接换算成行走能力。','',
           '## 模型来源与重建','',
           '官方各关节零位、转轴和限位是布置基准。`frame/layout.py` 定义 1.60 倍装配坐标和每个模块的刚体变换。`frame/refit.py` 使用上一版的世界坐标连杆，保持安装面和孔阵列刚性并移动中间自由跨距。更改时先另存工作副本，运行这些生成脚本会覆盖当前产物。','',
           '骨架先经过 `fit_reliefs.py` 和 `working_clearance.py` 的运动切除。强化后的承力件由裁切实心坯料形成。髋偏航连杆对应 `frame/reinforce_hip.py`、`hip_windows.py`、`hip_running_fit.py`、`hip_inner_web.py` 和末次 `hip_running_fit.py --trunk-only`。从交付包直接复刻这两个成品时可用 `frame/rebuild_hips.py`，它从 `reference/hip_prefit/` 内已完成内侧腹板的专用坯料开始，根据制造版中轴扫掠余量重建。改过中轴后可运行 `--refit-trunk` 重新计算该余量。若重新设计，前期重建的完整髋坯留作 `hip_windows.py` 和 `hip_inner_web.py` 的输入。小腿、髋侧倾以及中轴的生成、补强与精修见 `thigh/`，头部三件可从 `skin/rebuild_head_supports.py` 重建。多件协同裁切使用邻件的真实表面，最终交付几何以世界坐标 STL 为准。','',
           '从项目根目录运行 `python compact_small/frame/verify.py`、`replay.py`、`check_range.py`、`check_ports.py`、`export.py` 即可在现有完整世界坐标模型上重新测量和导出。后四个脚本也在 `compact_small/frame/` 中，环境需含项目 CAD 依赖和 python-fcl。','']
    (OUT/'专用连杆与限位.md').write_text('\n'.join(body))
if __name__=='__main__':main()
