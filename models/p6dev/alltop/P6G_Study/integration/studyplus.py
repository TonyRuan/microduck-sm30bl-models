from document import *
def finish():
 m,w=inplace()
 sheets=entries()
 saved=sum(x['delta']for x in sheets if x['base']=='P6F')
 assert abs(sum(x['n']*x['chosen']for x in sheets)-m['net_solo_g'])<.001
 assert abs(w+saved-3369.112)<.002
 assert abs(w-3347.01813)<.005
 res=read(R/'data/results.json');prior=read(O.parents[1]/'data/results.json')
 amb=res['blind_new'];ext=res['range_new'];nom=res['nominal_new']
 def val(q):return f"{q['both']}/{q['count']}"
 g=read(D/'walkG0.json');gp=read(D/'walkF0.json')
 t=read(D/'matched.json')
 added={k:a-b for k,(a,b)in t['totals'].items()if a>b}
 print('new overlaps',added)
 assert not any(a['hits'] for a in read(D/'rangeG.json'))
 assert read(D/'coupled.json')['now']==0
 assert all(not any(v['mm3'][1]>v['mm3'][0]+.005 for v in read(D/'zero.json')['intersections'].values())for _ in [1])
 notice='**先断电试装。** 建议先核对单轴、腰梁与双髋、头部两桥和后托。需核对线束、螺钉突出量、活动间隙与支撑拆除。整机未获实物验证，尚不建议整批打印或直接执行仿真中的跌倒起身动作。'
 compare=f'''# MicroDuck P6G · 装机件审核与整机验证

[返回总览](README.md) · [27 件图形对照](compare.html) · [逐件数据](逐件取舍.csv)

{notice}

![P6G 代表件](overview.png)

## 从哪一层重新开始

按 P6F 装机清单核对 27 种、83 个实体。三个校准量规与两件电池、电控外形样块只测尺寸，不参与承载，未改变尺寸。之前已完成拓扑优化的六种外壳直接沿用 P6F。其余 21 种均重新做有限元密度优化，14 种共 28 个实体换成新版，7 种沿用 P6F。整机维持 15 个 SM30BL、完整颈部和可动喙，无额外护架。

| 组件 | 处理旧孔的依据 | 本轮净减重 |
|---|---|---:|
| 腰梁、后托与四个髋桥 | 腰梁回到 8 个椭圆孔和 4 道槽之前，恢复可用域约 35.81 cm³。后托恢复 24 个桁架窗口约 14.23 cm³。髋桥保留已确认的端口、工具与运动扫掠。 | 10.78 g |
| 头部三桥与颈杆 | 跳过历史周期挖孔，头部承架另外放开两条旧轮廓边界。在 1 mm 旧孔掩模中有 1,573 个网格中心重新获得设计自由度。两根颈杆切片增重，沿用旧件。 | 7.82 g |
| 左右大腿、小腿、脚板 | 长槽为接插件路径，圆口用于检查副轴，安装孔、止挡与地面接触位置保留。第一轮脚板候选增重，备选单窗只省约 0.03 g/只，保留原脚板。 | 1.83 g |
| 15 套关节模组 | 固定座和活动叉从旧窗口之前恢复。15 个固定座合计减 1.66 g。活动叉合格版略增重，驱动板只省约 0.025 g/片，压盖没有足够开窗空间，后三件不换。 | 1.66 g |

最终腰梁和后托在旧件以外分别新增了约 15.94 和 5.01 cm³ 实体，同时从别处去掉更多材料。头部承架、俯仰偏航桥和偏航横滚桥在历史减重掩模内实际保留的材料约为 45、911、6,714 mm³，采用 0.25 mm 子网格估计。没有用“恢复多少材料”作为目标。固定座经独立求解后仍在旧孔位置去料。早期部分轮廓兼有装配和避让职责，无法明确为纯减重的空区继续保留，未将整机外包盒全部实心化。

[拖动查看后托的 32 轮求解与旧孔叠图](tray.html) · [腿脚密度演变](leg_density.png)

![后托的实际截面对照](tray.png)

## 求解、切片和判定

每组均从均匀设计密度开始，使用 SIMP 惩罚、密度滤波、有限元静力求解、灵敏度与最优性准则迭代。固定连接区、功能限位和可制造方向按件指定。变量数量、工况、差分校验和历史场见研究包。按等密度值提取几何并处理窄边、圆角与运动让位。候选用实际二值实体再做独立网格复算。每个件的工况不同，不能用表中比值比较两个不同零件的绝对承载力。

本轮采用门槛由本项目选定。新换件所测静力工况的最低刚度比均至少为 P6F 的 95%，且同参数切片装机净重确有下降。头桥和关节评估含载荷组合，腿件含偏载等项目，腰梁和髋部按各项力及力矩分别复核。最小值来自大腿，约 95.06%。此门槛仅用于本轮 21 种候选筛选。此前六件外壳没有统一达到此门槛，面板尤其不宜承力，禁止提着面板搬运。

有限元按均质线弹性材料筛查，无法代表真实 FDM 层间、填充、螺纹连接、疲劳或冲击。切片保留 P6F 的实际逐件参数，用 PETG 1.27 g/cm³、0.4 mm 喷嘴、0.2 mm 层高。设计密度与打印填充率分开处理。求解存在网格、载荷选择和轮数限制，没有证明全局最优。

| 质量估计 | P6F | P6G |
|---|---:|---:|
| 83 件逐件切片净重 | 1092.16 g | {m['net_solo_g']:.2f} g |
| 分盘切片净重 | 1092.37 g | {m['net_group_g']:.2f} g |
| 计入支撑、外沿与量规的总耗材 | 1625.96 g | {m['filament_with_gauges_g']:.2f} g |
| 整机含电池和电控 | 3369.11 g | {w:.2f} g |

装机估重使用逐件切片净重。两种切片口径会随路径与排列略有差异。减重 {saved:.2f} g 占打印件 {100*saved/1092.163:.2f}%，占整机 {100*saved/3369.112:.2f}%。235 g 电池、100 g 电控、绑带与软垫合计 10 g。分盘总耗材另加两件可选空样。头部俯仰偏航桥在离床 0.1 mm 处截面约 18.4 mm²，保留支撑和 10 圈外沿，务必逐层检查附着、拆支撑路径和熔接。

## 几何与运动复核

- 重算 37 段合拢路径，共 44,830 个采样位姿，未发现可视装配件相交。检查不含装配时的手、工具和柔性线束。零位单独对装机件和补充五金筛查。左右大腿止挡首次接触角约 54.025°，颈前杆约 55.025°，与原校准一致。
- 腰梁与左右后插头在原版各 421 个偏航姿态中分别相交 55 次，修订后为零。联动复核覆盖髋偏航、横滚的左侧 6,205 和右侧 4,165 个组合。活动叉与驱动板均无相交，采样最小间隙约 0.562 mm。舵盘还以旋转包络复核。固定座、铜嵌件与接插件仍需实物量规。
- 头部横滚 −8° 至 +11°、下喙 0° 至 30°，以 0.5° 步长共 2,379 个组合，对口部活动叉和驱动板检查。原版有 414 个组合相交，P6G 为零，最小名义间隙分别约 0.479 与 0.496 mm。偏航两桥间距约 0.535 mm。嘴部舵机壳在横滚 +11° 附近仍仅约 0.20 mm。
- 上述为特定运动副静态扫掠，并非整机任意姿态无碰。零件定位、首层误差和挠曲都可能吃掉间隙。旧 9 mm 绑带与腰梁存在受载夹压风险。用惰性配重代表电池与电控等共 345 g，连同已装绑带和软垫计入。出现压线、变形或卡滞时停止。

## 同一控制器回归

更新最终网格、质量、重心、惯量和站姿预载。重心与惯量按均匀实体形状和逐件切片质量估算。沿用 P6C 反馈控制、原有简化接触体和止挡，不重新训练策略。站姿颈俯仰锁定其余关节的等效惯量由 0.018581 降到 0.018390 kg·m²，下降 1.03%。重力矩绝对值由 0.2530 降至 0.2476 N·m。

8 秒标称行走前进 {g['dx']:.3f} m，交替换脚 {g['alternations']} 次。最吃力轴仍是右踝，所请求力矩绝对值的 99 分位从 {gp['p99']:.4f} 到 {g['p99']:.4f} N·m，出现任一轴限幅的合计时间从 {gp['sat_ms']} 到 {g['sat_ms']} ms。没有证据说明跑跳力矩裕量显著扩大。

| 起身组别 | P6F 站稳且几何通过 | P6G 仅站稳 | P6G 站稳且几何通过 | P6G 起身头颈力最高 |
|---|---:|---:|---:|---:|
'''
 for key,label in [('nominal_new','八种标称姿势'),('blind_new','常规扰动'),('range_new','扩展扰动')]:
  a=res[key];compare+=f"| {label} | {val(prior[key])} | {a['stand']}/{a['count']} | {val(a)} | {a['stats']['head_rise_N'][2]:.1f} N |\n"
 compare+=f'''
每条 18.5 s，前 2 s 为落地，末 1 s 需持续站稳并双足承重。几何检查每毫秒核对跨连杆额外相交和二次止挡风险。常规组电池 230–240 g，摩擦 0.66–0.84，力矩比例 95%–100%，延迟 1–4 ms。扩展组分别为 200–300 g、0.55–0.90、90%–100%、0–7 ms。均为已用过的场景与种子，比例不能当实机成功概率。力值取头颈法向力合计的 5 ms 滑动平均峰值，相交后力值仅供诊断。

常规组未站稳为 {', '.join(amb['not_stable']) or '无'}，几何未通过为 {', '.join(amb['bad']) or '无'}。扩展组未站稳 {len(ext['not_stable'])} 次，几何未通过 {len(ext['bad'])} 次，二者可能重合。更严格的关节行程与主动速度联合判据通过 {sum(a['strict'] for a in res.values())}/120。仿真包和研究包保留失败记录。

{notice}
'''
 for d in (P,R,Z):
  cp(D/'index.html',d/'compare.html');cp(D/'overview.png',d/'overview.png');cp(D/'逐件取舍.csv',d/'逐件取舍.csv');doc(d/'review.md',compare)
 assert not added
 ja=read(D/'core/joint_audit.json')['results']
 assert (len(ja),*[sum(q[tag]for q in ja.values())for tag in ['samples','old_hits','new_hits']])==(68,190604,1880,0)
 vals=[float(x['max_deg'])for x in csv.DictReader((R/'data/results.csv').open(encoding='utf-8-sig'))]
 assert len(vals)==120 and min(vals)>.01
 for d in (P,R,Z):
  for nm in ['tray.png','tray.html']:cp(D/nm,d/nm)
  cp(D/'leg/density.png',d/'leg_density.png')
  x=d/'review.md' 
  doc(x,x.read_text().replace('27 件图形对照','27 种图形对照').replace('最终腰梁和后托在旧件以外','最终腰梁和后托在旧件原本空缺的位置').replace('每条 18.5 s','每条 18.5 s').replace('估重使用','估重使用').replace('## 同一控制器回归','集成后的腰梁另用两版 XML 对照。左右髋偏航和侧倾两级共 68 个随动对象，190,604 次对象与姿态组合检查中，交叠计数从 1,880 降为 0。一个姿态可涉及多个对象。\n\n## 同一控制器回归').replace('仿真包和研究包保留失败记录。',f'仿真包和研究包保留失败记录。120 次起身的最大行程超限在 {min(vals):.3f}° 到 {max(vals):.3f}° 之间，全部超过严格判据允许的 0.01°。这反映仿真限位有弹性，需对照真实舵机校准。\n\n将 P6G 额外交叠的每一对零件、每一帧姿态换回 P6F 的网格复查，全部可复现。主要涉及左腿与后托、电控和躯壳，也有头部相邻连接件。此结果只说明相同姿态下旧件也会干涉。质量变化仍可能改变进入这些姿态的概率。'))
 for f in ['matched.json','walkF0.json','walkG0.json','walkF3.json','walkG3.json','coupled.json','rangeG.json','zero.json','changes.json','core/joint_audit.json']:cp(D/f,R/'data'/Path(f).name)
 for name in ['coupled_check.json','final_horn.json','joint_audit.json']:cp(D/'core'/name,P/'checks'/name)
 (P/'checks/horn_check.json').unlink(missing_ok=True)
 doc(P/'README.md', f'''# MicroDuck P6G · SM30BL 分阶段试装

{notice}

[逐件查看新旧几何](compare.html) · [取舍与验证](review.md) · [逐件取舍表](逐件取舍.csv) · [装配手册](guide/README.md) · [打印件清单](打印件清单.csv) · [分盘清单](分盘清单.csv)

![本轮选用的代表件](overview.png)

## 先验证局部

1. 先打 [00 量规](plates/00_fit.3mf)，用实物 SM30BL 复核安装耳和舵盘。再用 [01 单轴与左小腿](plates/01_ankle.3mf) 与 [左脚板](print/left_foot.stl) 验证副轴同心、转动与装入。已单打印的左脚板须从 02 盘移除，避免重复打印。
2. 按[双髋](hips/README.md)、[颈根](neck/README.md)、[止挡](stop/README.md)、[后托](battery/README.md)分组验证。试后托用惰性配重，连同绑带和软垫合计约 345 g。注意原 9 mm 绑带受载夹压问题。新腰梁复核见 checks/joint_audit.json、coupled_check.json 和 final_horn.json。
3. 对照[装配图](guide/pictures.md)和[合壳步骤](guide/shell.md)。头部俯仰偏航桥首层接触面小，保留外沿。嘴部壳体在横滚极限附近名义间隙只有约 0.20 mm，先装局部检查。不得强扳舵机。逐件[记录实称重量](guide/实称记录.csv)，以便校准仿真。

## 切片

13 个分盘文件共 15 次，05 盘三次。83 个装机件逐件净重估计 {m['net_solo_g']:.2f} g。计入支撑、外沿和量规的耗材约 {m['filament_with_gauges_g']:.2f} g，另有两件可选外形样块。含 235 g 电池的整机估重 {w:.2f} g。开孔和填充率已分别计入。

只需选择 STL 或 3MF 其中一种。3MF 仅存几何和摆放，导入后按分盘清单手动设置。使用毫米、100%、原方向、按层打印。基准为可用 220 × 220 mm 热床、PETG、0.4 mm 喷嘴与线宽、0.20 mm 层高、网格填充。检查首层、支撑拆除路径、外沿和热床禁印区。

![分盘设置](分盘图.png)

基于 Pollen Robotics MicroDuck 改制，采用 SM30BL 单边轴支承、优化的连接件、后托与外壳。详见[上游许可](licenses/UPSTREAM_MODELS.md)。
''')
 intro=(base/'P6F_Sim/README.md').read_text()
 doc(R/'README.md','''# MicroDuck P6G · 训练环境与回归记录

**仅用于仿真。** [结构取舍和验证](review.md) · [图形对照](compare.html) · [统计](data/results.json) · [120 条记录](data/results.csv) · [同姿态相交对照](data/matched.json) · [Gymnasium 自检](rl/selftest.json)

'''+intro[intro.index('优先用'):intro.index('[结构筛查记录]')].replace('约 0.400 m','约 0.403 m')+'基于 Pollen Robotics MicroDuck 改制，见[上游许可](P6/licenses/UPSTREAM_MODELS.md)。研究数据另见 P6G_Study。')
 for d in (P,R,Z):html(d)
if __name__=='__main__':
 studies()
 finish()
