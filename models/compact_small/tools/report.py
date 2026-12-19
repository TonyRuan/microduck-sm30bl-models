"""Write the fabrication and verification overview from the final measured artifacts."""
import json
from reference import ROOT, OUT

def read(p):return json.loads(p.read_text())
def main():
    current=read(OUT/'validation/assembly.json')['size_xyz_mm']
    prior=read(ROOT/'compact_small/reference/上一版数字验证.json')
    x,y,z=current;ox,oy,oz=prior['size_xyz_mm']
    lm=read(OUT/'validation/上一版与缩小版行程.json')
    m=read(OUT/'frame/motion-check.json')
    st=read(OUT/'validation/stance.json')['selected_angle_deg']
    grav=read(OUT/'validation/gravity.json')['scenarios'];g=next(row for row in grav['A2']['planted_feet_lean'] if row['angle_deg']==st)
    one=read(OUT/'validation/single_support.json')
    actions=read(OUT/'validation/actions.json')['actions']
    rep=read(OUT/'frame/matched-pose-replay.json')
    transfer=read(OUT/'validation/双足载荷转移.json')['by_servo']
    cargo=read(OUT/'tray/tray.json')['cargo_center_mm']
    peak=max(r['max_rated_fraction'] for r in actions.values())
    sensitive=read(OUT/'validation/load_variation.json')['forward_heavier_hardware']['servos']['A1_limited']['actions']
    ratios=[r['max_rated_fraction'] for r in sensitive.values()]
    varied_text=(f'旧限流版的最大估算值为额定的 {max(ratios)*100:.1f}%' if all(t is not None for t in ratios)
                 else '旧限流版在部分姿态未解出可行的静态平衡')
    ntested=sum(r['samples'] for r in actions.values())
    nold=sum(v['old_pass'] for v in rep.values());nmiss=sum(v['lost'] for v in rep.values())
    jaw=lm['axes']['mouth']['smaller_deg'];yaw=lm['axes']['head_yaw']['smaller_deg']
    supported=[k for k,s in one['sides'].items() if s['candidate']['passes']]
    statement='在本次有限的姿态搜索中，两侧均未找到同时满足条件的单足姿态。' if not supported else '本次搜索找到满足静力及几何条件的单足末态，支撑侧为 '+', '.join(supported)+'。'
    if not supported:
        left=one['sides']['left']['candidate']['by_servo']['A2']
        right=one['sides']['right']['candidate']['by_servo']['A2']
        if left['sole_margin_mm']<0 and right['sole_margin_mm']<0:
            statement+=f" A/2 模型选出的无碰撞候选中，左、右支撑时重心投影分别落在脚底外 {-left['sole_margin_mm']:.1f} 和 {-right['sole_margin_mm']:.1f} mm。"
    coverage='15 根轴全部覆盖了上一版通过的单轴区间。' if lm['all_previous_single_axis_intervals_covered'] else '部分单轴的极限有所收窄，逐轴数值见行程对照文件。'
    compliance=read(OUT/'validation/工作载荷下连杆变形.json')['ports']
    worst_name,worst=max(compliance.items(),key=lambda pair:pair[1]['max_translation']['port_translation_mm'])
    part_zh={'trunk':'躯干至颈部的连接架','neck_rear':'两片并联颈板','left_roll_pitch':'左髋侧摆至俯仰连杆',
        'right_roll_pitch':'右髋侧摆至俯仰连杆','left_yaw_roll':'左髋偏航至侧摆连杆','right_yaw_roll':'右髋偏航至侧摆连杆',
        'left_shin':'左小腿','right_shin':'右小腿','head_pitch_yaw':'头部俯仰至偏航连杆'}
    path=ROOT/'compact_small/README.md'
    s=f'''# MicroDuck 缩小版 · 15 × SM30BL · 家用 FDM

以公开 MicroDuck 零位模型的 1.60 倍设计外壳。这版前后长 **{x:.1f} mm**、左右宽 **{y:.1f} mm**、高 **{z:.1f} mm**。上一版对应 {ox:.1f} × {oy:.1f} × {oz:.1f} mm。新版降低 {oz-z:.1f} mm，长宽高外接长方体的体积减少 {(1-x*y*z/(ox*oy*oz))*100:.1f}%。图中按同一把厘米尺对齐脚底。官方模型、上一版和新版的头宽与身高之比均约 34.7%。

**实机状态**　已完成机械建模和数字验证。尚未完成实物试装、持续负载或独立行走验收。若需要可独立行走的成品，先做单脚踝首件和承力件试验。

![官方、上一版及本版实际尺寸](outputs/views/三版实际尺寸.png)

| 查看与制作 | 文件 |
| --- | --- |
| 零位整机，旋转查看 | [轻量 GLB](outputs/assembly/MicroDuck_SM30BL_Small.glb) · [完整 STEP](outputs/assembly/缩小版_全装配.step) |
| 看已验证的双足动作 | [直接看 GIF](outputs/views/双足动作.gif) · [动作动画 GLB](outputs/assembly/双足动作预览.glb) · [静态站姿 GLB](outputs/assembly/双足站姿.glb) |
| 首件、装配及采购 | [脚踝及单关节试装](outputs/joint/关节加工与首件.md) · [装配顺序](装配顺序.md) · [整机 BOM](整机BOM.csv) · [首件与实机验收](首件与实机验收.md) |
| 已摆盘的打印 STL，单位 mm | [关节四件组 × 15](outputs/joint/print/) · [12 个机架件](outputs/frame/print/) · [左右大腿](outputs/thigh/print/) · [外壳及双脚](outputs/skin/print/) · [电池托架](outputs/tray/print/) |
| 对照原版外形 | [轮廓叠图](outputs/views/原版轮廓叠图.png) · [尺寸与轮廓测量](outputs/validation/proportions.json) |

## 缩小了哪些地方

舵机、圆舵盘、M3 安装孔、轴承和隔套均保留实际尺寸。飞特 A/2 的标称外形为 54 × 28 × 40.1 mm，每颗 102 g。作为体量参照，标准 ROBOTIS XL330-M288 为 34 × 20 × 26 mm、18 g。十五颗飞特舵机本身约 1.53 kg。原版公开模型内有 XL330 系列的不同网格，这里以标准款说明尺寸差异。[飞特规格](https://ftservo.github.io/ftservo-wiki/products/models/sm-30bl-c001/main/) · [ROBOTIS 规格](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/)

头内几颗舵机保留足够分隔，通过缩短颈部的空段、重新安排髋膝之间的距离与摆向、重建小腿和头内安装座来降低身高。每个脚踝仍由外侧舵盘驱动，内侧以 MR105ZZ 轴承和 Ø5 × 8 mm 金属隔套形成第二个支点。脚掌用四颗 M3×8 从脚底连接活动叉。两边各有一套，沿同一根俯仰轴转动。[左右脚踝同轴测量](outputs/validation/双脚踝支撑.json) · [支承图解](outputs/views/单边轴支承.png) · [舵机尺寸、版本和舵盘规格](../sources/servo/README.md)

整机最宽处在左右大腿外板，髋关节和膝关节的活动叉位于其内侧。大腿保留 3.0 mm 外板，承力筋朝内加厚。两根小腿连杆按缩小后的接口位置重建，并在薄弱处补筋。头壳外表面及喙沿用官方模型，两半对角摆放约 175 × 174 × 74 mm。全套共 30 种正式打印件、装机 86 件，可用 220 × 220 × 250 mm 机型分别摆放。每种 STL 的数字切片均核对哈希、有效挤出路径及床面边界。大装配 STEP 为可分别选取的 161 个实体；壳体和部分连杆保留离散平面。小五金按 BOM 装配，数字干涉模型单独计入紧固件与插头的几何占位。[外壳装配](outputs/skin/外壳与装配.md) · [打印与 STEP 回读](outputs/validation/delivery.json)

## 十五轴运动与旧版对照

整机模型检查了 {m['parts']} 个实体或占位件，零位未发现超过 0.008 mm³ 的交叠。单轴以 1° 步长扫描；{coverage} 嘴部从闭合位置可到 {jaw[1]}°，头偏航单独转动可从 {yaw[0]}° 到 +{yaw[1]}°。还用同一批 400 个十五轴组合姿态重放两版。上一版通过的 {nold} 个样本里，本版通过 {nold-nmiss} 个。有限采样不能作为任意组合的控制限位。实际画线、紧固件头高和打印变形都需在实物上复核。[逐轴对照](outputs/validation/上一版与缩小版行程.json) · [组合姿态逐条重放](outputs/frame/matched-pose-replay.json) · [关节行程与机架说明](outputs/frame/专用连杆与限位.md) · [36 个安装端口](outputs/validation/ports.json)

| 同一批抽样 | 上一版通过 | 缩小版通过 | 上一版通过、本版未通过 |
| --- | ---: | ---: | ---: |
'''
    for amp,r in rep.items():s+=f"| 各轴 ±{amp}°，嘴部 0 至 +{amp}° | {r['old_pass']}/{r['tested']} | {r['new_pass']}/{r['tested']} | {r['lost']} |\n"
    s+=f'''
## 双脚落地与单脚支撑

在背托内以 250 g 模拟电池与电控，装载包络为 28 × 58 × 90 mm，中心位于 ({cargo[0]:.1f}, {cargo[1]:.1f}, {cargo[2]:.1f}) mm。按 A/2 每颗舵机 102 g、打印件按实体 PETG 计算，整机约 {g['mass_kg']:.2f} kg。上一版用相同假设估算为 {prior['nominal_A2_mass_kg']:.2f} kg；本版在髋部、躯干及头内增加了承力材料。双脚平放、机身后倾 {st:g}° 时，A/2 的重心投影距双足支撑区最近边缘约 {g['margin_mm']:.1f} mm，最大保持力矩约 {g['peak_Nm']:.2f} N·m。额定力矩依据厂家规格，实际持续承载与温升有待实测。[静载结果](outputs/validation/gravity.json) · [足底与地面检查](outputs/validation/stance.json) · [托架试配](outputs/tray/fit.json)

动作预览包括张嘴、左右转头、点头、歪头和双腿屈伸五项，均从上述平地双足姿态出发并返回。{ntested} 个采样姿态分别检查了整机干涉、地面、脚底支撑区和关节重力矩。屈伸段双膝转过 14°，髋部高度变化约 {actions['双腿屈伸']['hip_displacement_mm']:.1f} mm。两种舵机规格中算得的最高静载比例为 {peak*100:.1f}%。将线束和紧固件从每轴 14 g 增至 20 g，同时将载荷重心向前移 10 mm，{varied_text}。这些都是对离散姿态的准静力计算。[五项动作记录](outputs/validation/actions.json) · [质量及配重敏感性](outputs/validation/load_variation.json)

在上述静站姿态、双脚保持接触时，以各轴静载不超过额定 90% 为约束，A/2 理想模型可将约 {transfer['A2']['left']['fraction']*100:.0f}% 重量移向左脚，或约 {transfer['A2']['right']['fraction']*100:.0f}% 移向右脚。单脚测试要求支撑余量及另一脚离地均至少 1.9 mm，并同时满足地面、硬件不干涉和两种舵机的额定静载条件。{statement} 47.6 cm 版在相同方法下也未通过单足检查。连续迈步还依赖落脚控制、地面摩擦、供电、电机速度和温升。这份交付用于机械试装和双足动作验证，尚无实机行走结果。[载荷转移](outputs/validation/双足载荷转移.json) · [缩小版单足试算](outputs/validation/single_support.json) · [上一版单足试算](reference/上一版单足试算.json)

## 承力件的弹性和实测边界

对上述双足姿态，还将重力与足底反力转换成各连接面上的三向力及力矩，以均质材料 E=1.5 GPa、理想刚性螺接为条件估算变形。在已计算的连接件中，{part_zh.get(worst_name,worst_name)}的最大接口平移为 {worst['max_translation']['port_translation_mm']:.2f} mm。该位移是连接件本身的相对挠度。头部在五个演示动作内的最小采样刚体间隙约 0.62 mm，在 +12° 横滚时缩至 0.50 mm。各件会共同变形，这一窄间隙仍需带载实测。[头部支架尺寸、间隙与投影](outputs/validation/head_support_geometry.json) 机身实际填充、层纹方向、嵌件、舵机回差、动态落脚及疲劳均会影响结果。[各端口作用力与力矩](outputs/validation/端口静载.json) · [工作姿态的连杆变形](outputs/validation/工作载荷下连杆变形.json) · [实物验收步骤](首件与实机验收.md)

## 来源与许可

Pollen Robotics 保有原始 3D 模型版权。本项目在公开仿真网格和轴坐标基础上修改比例、安装座、连杆、从动支撑、托架、喙和足底，生产机械 CAD 未公开。整机组合及派生模型按 CC BY-NC-SA 4.0 分享，上游软件与 MJCF 依上游 Apache-2.0 许可。飞特尺寸资料版权归原发布方。[官方固定源版本](https://github.com/pollen-robotics/microduck_rl/tree/5cb94acc14fdaeca0e0e2b20e076b18761db0aaf/src/mjlab_microduck/robot/microduck) · [上游模型许可](../sources/microduck/LICENSE-MODELS.md) · [飞特型号资料](https://ftservo.github.io/ftservo-wiki/products/models/sm-30bl-c001/main/)
'''
    path.write_text(s)
if __name__=='__main__':main()
