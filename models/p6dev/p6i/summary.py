from prepare import *
import csv,collections,itertools,numpy as np
out=H/'out'
st=collections.defaultdict(list)
pairs=collections.defaultdict(collections.Counter)
for row in csv.DictReader((H/'data/all192.csv').open(encoding='utf-8-sig')):
 key=row['suite']
 if key in ('derate','fine'):key=str(round(float(row['percent'])))
 st[key].append(row)
 c=read(out/(row['suite']+'_new')/(row['tag']+'_cad.json'))
 assert row['sha256']==c['sha256'] and c['count']==18500
 pairs[key].update([k for k,v in c['other_hits'].items()if v])
assert sum(map(len,st.values()))==192
stats=read(H/'data/results.json')
assert len(read(out/'nominal_legacy/summary.json'))==8
assert not any(x['getup']for x in read(out/'nominal_legacy/summary.json'))
nom=st['nominal']
def n(k,key):return sum(int(r[key]) for r in st[k])
def line(k,label):
 count=len(st[k]);mx=max(max(float(r['knees_L_max']),-float(r['knees_R_min']))for r in st[k])
 return f"| {label} | {n(k,'getup')}/{count} | {n(k,'both')}/{count} | {n(k,'strict')}/{count} | {mx:.3f}° |"
mainlines='\n'.join(line(k,l)for k,l in [('nominal','标称'),('blind','常规扰动'),('range','扩展扰动'),('sensitivity','移走 50° 数值支撑')])
derate='\n'.join(line(k,k+'%')for k in ['99','98','97','96','95','90','85','80'])
g=list(csv.DictReader((H/'data/group_test.csv').open(encoding='utf-8-sig')))
assert len(g)==80
def group(k,r):return sum(int(x['stood'])for x in g if x['group']==k and int(x['percent'])==r)
grouplines='\n'.join(f"| {name} | {group(k,95)}/8 | {group(k,90)}/8 |" for k,name in [('hips_pitch','双髋俯仰'),('head_pitch','头俯仰'),('neck_pitch','颈俯仰'),('knees','双膝'),('ankles','双踝')])
extras='\n'.join(f'| {p} | {pairs["blind"][p]} | {pairs["range"][p]} |'for p in sorted(set(pairs['blind'])|set(pairs['range'])))
assert all(not any('shin' in p and ('thigh'in p or 'hip_pitch/F01'in p)for p in pairs[k])for k in st if k!='sensitivity')
save(H/'data/unexpected_contacts.json',dict(pairs))
r=read(H/'rl/strict_test.json');assert r[0]['advance']>.39 and all(j['knee_violation'] and not j['stand_after_fall'] for j in r[1:])
doc=f"""# MicroDuck P6I · 双膝、质量和起身复核

**大腿和髋固定座的干涉已在设计行程内消除。建议先做断电试配。当前的起身还不能作为上机动作。** 模型保留 15 个 SM30BL、完整颈部、235 g 电池和原关节位置，没有增加护架。

[数值限位慢放对照](video/knee_support.mp4) · [八姿态回放](video/getups.mp4) · [98% 与 95% 对照](video/derating.mp4) · [分轴力矩报告](torque/README.md) · [192 条测试明细](data/all192.csv)

## 先看第 3.24 秒

以俯卧为例，控制器给两膝的最大目标屈角都只有 43°。在外力和惯性作用下，实际角度却超过了 50°。有 MuJoCo 关节限位时，这一段能借到反力，最大屈角为 50.49°。把该侧数值限位在内存里移至 56°，保留实体接触代理和同一控制器，最大屈角达到 52.75°，已超过小腿与髋固定座第一次碰撞的 51.53°。碰撞后的动力学只作诊断。

八个标称姿势里，膝关节数值限位的最大反力矩为 **5.13 N·m**，发生在左斜跌的右膝。这个值是求解器施加的约束反力矩，不能算成电机输出，也不能直接当成实体止挡设计载荷。消除提前干涉之后，CAD 在 50° 处仍有空隙，没有验证任何能在这个角度提供等效支撑的构件。移走这道数值反力后，八个姿势都没能站稳。当前最需要的是在接近 50° 前完成重心转移，再核验无数值支撑时的支撑路径与冲击。

## 机械与质量

![双膝机械让位与剖面](data/knee.png)

- 只替换 vol3 试配包的两根小腿，关节轴位和 16 处螺钉支座未动。左膝 −86° 至 +50°，右膝 −50° 至 +86°。原版在约 41.14° 开始碰撞，极限时每侧重叠 102.87 mm³。主切面让开大腿横梁，次切面让开 F01。
- 每侧 CAD 与打印 STL 分别扫 6,801 点，间隔 0.02°。最小采样净距为大小腿 0.950 mm、固定座和小腿 1.088 mm。连续角度保守下界分别为 0.936 和 1.074 mm。四网格八种静载工况中，最低相对刚度为 vol3 的 97.34%。均未包含 FDM 层间强度、轴承游隙、装偏和带载挠度。[机械报告](checks/knee/README.md)
- 27 种、83 件按 Cura 每段有效挤出量积分，按 1.75 mm 线材、1.27 g/cm³、0.4 mm 喷嘴及 0.2 mm 层高算打印件净重和一、二阶矩。用层中面线段近似材料分布，排除支撑与外沿。硬件、电控、线束、电池等沿用 110 条原质量项。按装配变换合成 16 个刚体的质心和惯量张量，再独立核对两份 XML。实际物料及打印件仍需回称。
- 打印部分 **1,017.71 g**，整机 **3,294.66 g**，站姿质心约 (−12.99, 2.28, 213.59) mm。相对 vol3 打印件仅减 **0.32 g**。相对上次 P6G 仿真 3,347.02 g 减 **52.36 g**，包含前一轮整机拓扑和切片更新。按 2,640 个相同姿态对照，站姿颈俯仰等效惯量 0.018390 → 0.018005 kg·m²，约降 2.10%。双膝各约降 0.75%。等效惯量取其他坐标固定时质量矩阵的对角元，含电机折算惯量。
- [切片质量清单](data/打印件清单.csv) · [刚体质量与惯量](data/links.json) · [同姿态比较](data/同姿态对照.csv) · [独立核验](checks/validated/README.md)。惯量六分量顺序为 Ixx、Iyy、Izz、Ixy、Ixz、Iyz。
- 地面接触用更新后的刚体凸包与足底接触点。旧大小腿凸包在约 33.75° 即报碰撞，现用实际首次接触处标定的局部接触代理。刚体动力学仍使用近似碰撞体。事后逐毫秒以 280 个 CAD 与五金网格核对自碰撞。髋和颈三个设计止挡按校准角度与原始表面复核。仅标称另查 CAD 对地面，软接触最低约 −1.69 mm。未模拟真实线束弯折与壳体弹性。

## 跌倒起身

原 P6G 控制器直接迁到新模型仅 0/8。调整了翻身时髋部动作、俯卧撑起时髋膝踝和颈部的时序，以及失败后头颈卸力。保留一轮重试，依据姿态和关节反馈切换动作。标称八姿势参与过调参，不能作为独立泛化验证。与 P6G 对比时，连同碰撞模型、惯量和动作都变了。

前倾、后倾、俯卧、仰卧、左右斜倒、左右侧卧均从预设倾角释放，最低接触点离地 2 mm。每次 18.5 秒，先落地 2 秒再恢复 16.5 秒。末 1 秒要求躯干接近目标朝向和高度、速度收敛、双脚各承重超过 3 N 且其余对地支持合计低于 1 N。此处未覆盖行走中绊倒、台阶或软垫。

| 情况 | 曾倒地且末秒站稳 | 站稳且无额外干涉 | 站稳且角度和主动速度合规 | 最大膝屈角 |
|---|---:|---:|---:|---:|
{mainlines}
{derate}

“无额外干涉”排除两个髋与颈部的三个设计止挡在许可压缩区内的接触。严格运动学检查要求恢复阶段所有轴超限不超过 0.01°，且主动驱动速度不高于模型空载转速。标称膝最大越界 0.559°，所有关节最大越界 0.612°。三项结果独立列出。184 条标称、扰动和降额测试中未再发现同侧大小腿或小腿与髋固定座的干涉。另在 80% 限扭的左侧卧失败场景中，左壳碰到左膝舵机外壳约 123 ms，该接触不在前述两处之内。另 8 条故意移走数值支撑，用来暴露撞击。

常规扰动每姿势 8 次，电池 230–240 g、摩擦 0.66–0.84、力矩上限 95–100%、延迟 1–4 ms、俯仰 ±2°、横滚 ±1.5°。扩展扰动每姿势 6 次，电池 200–300 g、摩擦 0.55–0.90、上限 90–100%、延迟 0–7 ms、两方向 ±3°。随机种子分别为 98240510 和 820318。常规与扩展各有 {stats['blind_new']['saved']} 和 {stats['range_new']['saved']} 次在重试后站稳且通过几何检查。下表统计各额外干涉涉及的试验数，一次可有多处。

| 碰撞对 | 常规扰动 | 扩展扰动 |
|---|---:|---:|
{extras}

## 力矩和动作敏感性

![标称尝试各轴触限](torque/torque.png)

沿用本项目 12 V 检验模型。模型上限 0.980665 N·m，空载 73 rpm，正向高速时按速度包络削减输出。结果依赖这一组假设，没有实测电流、母线压降、热衰减、舵机回差或机械止挡刚度。降到 98% 仍能站稳 8 次，97% 剩 7 次，96% 剩 3 次，95% 为 0 次。统一限扭只改幅值上限，空载速度保持不变。不能直接据此换算真实电池电压或跑跳余量。

八次标称主动起身共 53.68 秒，至少一轴触限占 71.25%，旧仿真约 70.98%。颈俯仰触限占 43.05%，最长连续 1.621 秒。仅准备侧翻就有 8.929 秒处于低速满载，累计时长为六次侧翻之和。最重连续一秒的扭矩 RMS 与模型上限之间，颈俯仰差约 0%，头俯仰差 1.8%，双膝差 8.5% 和 8.6%。这是负担指标，不等同连续热裕量或瞬间可调用的力矩。标称起身阶段头部对地法向力 5 ms 滑动平均峰值为 79.0 N，最初落地时为 202.3 N。

将每次只改一组输出上限的 80 次诊断单列。表中仅统计末秒站稳，保留数值限位，未逐条做 CAD 复核。髋部对降额最敏感，颈部的持续负荷最重。两项问题要分别处理。[分组数据](data/group_test.csv)

| 只限制这一组 | 95% | 90% |
|---|---:|---:|
{grouplines}

"""
(H/'README.md').write_text(doc+(D/'usage.md').read_text())
print(mainlines);print(derate);print(extras)
