from engine import *
stats=read(D/'summary.json')
ls=['# 腿、脚板及单轴模块逐体素优化','',
'十种研究候选均以 P6G 为比较基准。print 保存打印坐标，cad 保存关节或装配坐标，单位为毫米。候选中含切片增重或薄壁件，装机选用以整机最终清单为准。','',
'| 部件 | 自由体素 / 全部入模体素 | 最低刚度比 | 原孔回填 mm³ | 在旧空区保留 mm³ | P6G 单件 g | 候选 g |',
'|---|---:|---:|---:|---:|---:|---:|']
for n,r in stats.items():
 file=D.parent/'slices'/r['print_sha256'][:16]/(n+'.json');old=read(L/'P6G_FDM/checks/slicing'/(n+'.json'))
 q=read(file);assert q['sha256']==r['print_sha256'] and q['settings']==old['settings']
 ls.append(f"| {n} | {r['variables']:,} / {r['total_voxels']:,} | {100*r['min_ratio']:.2f}% | {r['restored_mm3']:.2f} | {r['restored_in_final_mm3']:.2f} | {old['mass']:.3f} | {q['mass']:.3f} |")
ls.append('''
## 哪些孔可以恢复

- 大腿件取 alltop/leg/stock 中 P6F 的带止挡版本。compact_small/thigh/build.py 只取官方大腿截面外边界，另切后插头槽、两处副轴观察孔、端口孔与装配通道。P6G 三处开窗恢复为空白设计材料，内侧 |Y| ≤ 104 mm 的梁和限位楔保留。
- 小腿回到 p3dev/structure/finalshape.py 的第 27 组结构。p3dev/structure/search.py 依照膝端及踝端各四个孔的坐标生成通孔、沉台及通向外部的装入路径。去掉 P6G 两个减重窗的限制，前后腹板、上翼及过渡曲面可以独立调整。
- 脚板按 p2study/layout/plates.py 的 m0 版本，从原足底 48 个外缘坐标的凸包构造。原件无额外装饰孔，四个孔均为踝端紧固件所需。每边保留斜跟，并复测 50 个足底触点到网格的距离，变化小于 0.00001 mm。两脚候选切片均增重。左脚更高的提取阈值 0.62 虽然减重约 0.15 g，但复核最低仅 91.18%，不采用。
- F01 采用 compact_small/outputs/joint/parts 的原件。agile_hardware/joint/model.py 曾加两处侧壁开口，P6G 又用密度场重做。本轮恢复整个侧壁。优化变量独立，几何提取时对可匹配的左右体素取较大密度以兼容两侧装法。opposite.json 对反向夹持也用三套网格重算。
- F02 的 6 × 9 mm 底端减重槽来自 agile_hardware/joint/model.py。回到 fit_42/servo/parts 修订叉，保留舵机装入所需的 Y=15.6 mm 让位。初次尝试同时恢复上梁窗口时，P6G 的头部偏航横滚桥与叉重叠 22.85 mm³，额外细网格刚度也不足。两件同属一个刚性连杆。故重新保留原上窗，只恢复底端 284.54 mm³ 并从均匀密度重算。新增材料相交体积为零，接口贴合数值残余由 0.000063 降至 0.000059 mm³。见 bridge.json。rejected_F02 是弃用试验，禁止用于打印。
- F03 和 F04 取自 compact_small/joint/build.py。驱动侧中心孔、四个舵盘孔和两处螺钉沉孔均保留。轴承盖保留两端沉孔与压圈带。F04 厚度只有 1.7 mm，减重很少且局部凹陷较薄，建议沿用 P6G。

## 算法和复核

10 个独立求解共 88,420 个自由体素，覆盖 172,643 个入模单元中的 51.2%。每个自由体素单独设置设计变量，从均匀密度开始，使用三维锥权滤波、SIMP 惩罚和最优性准则更新，34 轮。滤波灵敏度含转置项，首轮方向导数用中心差分抽查，最大相对误差 1.84×10⁻⁶。density_variation 统计同轴不同深度的末轮密度差异。以左小腿 Z 方向为例，998 个多单元列中有 693 列密度跨度超过 0.05。

采用八节点线弹性实体，弹性模量 1500 MPa，泊松比 0.34。单轴模块对载荷基的柔度矩阵求相对 P6G 的广义特征值，以十次幂均值评估组合响应。大腿及小腿使用三向力、三向力偶、两种偏载，大腿再加入五处侧向压载。脚板使用十二种地面反力，复核另加双点前掌、后跟及三个方向力偶。腿脚按各工况相对柔度的十次幂均值求解。

三维等值面用 Marching Cubes 重建并从原毛坯做实体差集。固定区由各工况、接触区、轴承/紧固件和定位面指定。低密度小碎片和封闭内腔不用于开窗。F02 角部一个不足 0.1 mm³ 级的游离碎屑组从最终实体中排除。每个候选均为一个闭合体。零件导出后逐件以三套网格重算，与同网格 P6G 的受力节点、力和夹持自由度散列一致，无孤立体素被舍弃。刚度比不代表实际层间强度、冲击寿命或装配公差。

insertion.json 按 fit_42/servo/verify_path.py 对两方向的 84° 裸叉复测。各 601 个舵机装入位置与 841 个回正角，进给最小采样净距 0.506 mm。回正中活动叉与固定座最小 0.179 mm。螺母工具包络和舵机间接近相切，需用实物检查。该检查不含相邻连杆或柔性线束。

## 记录与重算

summary.json 对应最新候选。fields 逐件保存网格中心、自由掩码、34 轮密度、方向差分误差和柔度记录。selected、fine 和 opposite.json 保存各网格复核。tests、fea、spool、最初的日志和探索脚本可含未采纳结果，勿据此点件。研究脚本依赖原工程的几何、alltop/joint/fe.py、alltop/leg/solve.py 与 robust.py、原有 Accelerate 稀疏求解器及 vol3/place.py。保持工程目录结构，在副本中复算会覆盖输出。

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
python -B rerun.py --solve
```

已保留 fields 时，省略 --solve 即可直接从密度场复核选定阈值。切片净重按 P6G 相同逐件配置，实际用料和支撑拆除仍需试印。
''')
(D/'README.md').write_text('\n'.join(ls))
