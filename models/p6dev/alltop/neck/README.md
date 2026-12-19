# P6F 头颈连接件的多工况拓扑优化

本目录仅包含三个头部桥件和前后两根颈杆。打印坐标保留 P6F 的 XY 基准，Z 仅平移至最低点恰为零，模型因轮廓改变，包围盒原点可能变化。装配按 summary.json 中的 print_to_assembly 刚体变换（mm），不要按新包围盒重新注册。前杆使用 P6F_Sim/P6/probe/cad/neck_front.stl，有完整前端止挡。其余四件从 P6F_Sim/P6/simulation/assets 同名 CAD 读取，均用 P6F_FDM/print 三角形顶点一一配准。

## 材料如何重新分配

* 三座桥追溯至 compact_small/reference/head_stiffener_stock 与 head_link_meshes。antecedent.py 在进程内跳过 compact_small/skin/head_finish.py 的周期肋与减重掩模，重新执行原装配和活动让位，remap.py 再施加 agile_hardware/frame/cut.py 的轮廓与 fit_42/paths/head/build.py 插入刀体和紧固工具通道。原文件未改动。
* 不直接交换旧版和重建毛坯。早期运动布尔顺序会连带改变别的避让面，尤其是 carrier。restore.py 对比原件，从重建实心域只恢复经端面、孔轴、放置范围、周件运动等约束后仍可回填的明显空区，叠回原件并圆顺。首轮恢复约 22、2656、13115 mm³ 作为可设计材料。随后另对 carrier 放开轮廓。最终与 P6F 闭合网格的布尔差测得三个桥件实际新增材料分别约 377、1045、7260 mm³。summary 中 restored 和 restored_mm3 为这三件的总新增实体，包含边界变化。legacy.json 用原 1 mm 周期掩模每边细分四份估算严格落在历史掩模区域的返料，三件分别约 45、911、6714 mm³。低于 0.25 mm 的边界层采样误差可能很大，应以两种口径分别解读。
* carrier 的 14008 个原孔中心里，P6F 本身已有 11611 个处于实材内，另外 1515 和 882 个被 XY 和 XZ 早期轮廓剪去。按两个集合逐点比较，既在旧轮廓内又仍为空的旧孔中心为 0。opened.py 撤销两处外轮廓、保留原装配及打印长宽高与插入刀体。完整运动及服务让位后可回填 1862 个，约束原长宽高及通路后有 1573 个进入材料分配。第三轮独立均匀初值的 51 步谱优化保留 48 个旧孔中心，最终选用此版。详见 carrier_space.json 和 opened/。
* 前后颈杆各有 8 个紧固孔，原截面是带边肋的实腹板，在该版本未发现可直接取消的旧减重窗。独立求解后，对低密度区沿厚度投影、横向对称化、开圆顺通窗。为弥补腹板抗扭损失，各在原槽两侧向内增宽 0.55 mm 边肋，不超出肋间包络。前后杆合计仅减约 7 mm³，后杆略增 2.27 mm³。两端与止挡均保留。边肋返料在 added_mm3 单列，不计入旧孔恢复量。

## 计算方法

采用规则八节点线弹性六面体、2×2×2 高斯积分，等效各向同性 E=1500 MPa、ν=0.34。第一接口四处螺钉座的环带固定；第二接口四座环带用最小范数节点力精确施加 Fx/Fy/Fz 各 1 N、Mx/My/Mz 各 1 N·mm。端面、螺钉及止挡区不可优化。体积分数预算只作用于可设计区域。SIMP 采用 E/E₀=0.0001+0.9999ρᵖ、p 从 1 续增到 3，空间线性密度滤波、滤波转置传梯度、带步长限制的最优性准则更新。每步重新组装和分解刚度矩阵，51 步记录，另用随机方向中心差分检查梯度。

第一轮对六单轴相对柔度取五次幂平均。三座桥再从均匀场独立启动第二轮，以每次求解的 6×6 柔度矩阵 C 和 P6F 柔度 C₀ 的六个广义特征值求五次幂平均。导数用当步特征向量组合位移场计算，优化包含弯扭混合最不利方向。field 和 spectral 分别保存初轮和第二轮逐步密度 NPZ、求解参数和轨迹 JSON。trace 的 n 是设计变量数，非结构力学自由度数。未把松弛密度的刚度当作成品刚度。

提取时对最终密度场做邻近延拓、平滑、等值面裁切与实体布尔，试多档阈值后重读二值 STL，逐件在两个与优化网格不同的步长上重算。min_axis_ratio 是六单轴 C₀ᵢᵢ/Cᵢᵢ 中的最小值，min_ratio 则取两网格上最小广义特征值 min eig(C₀,C)，包含任意六分量线性组合。verify 目录保存各分辨率的完整矩阵。min_ratio 是相对同一边界加载的线弹性刚度筛查，不能外推为极限载荷、寿命或关节力矩裕量。接触滑移、孔边应力、打印层间各向异性、冲击、线缆、夹持柔性和真实切片填充均未建模。双网格一致性不构成严格收敛证明。

## 结果与防干涉

5 件合计实体体积从 107940.1 降至 102484.5 mm³，省约 5.05%。这项几何量不等于实际耗材减重。最终落床平移、部件 SHA-256、“打印到装配”的齐次变换矩阵（列向量约定）保存在 datum.json 和 summary.json。三桥重算梯度方向导数相对误差低于 4×10⁻⁷，颈杆低于 3.1×10⁻⁶。

|零件|最终密度场与提取|体积变化|双网格最差组合刚度|单轴最差|
|---|---|---:|---:|---:|
|head_carrier|opened 0.49|−13.86%|96.91%|97.38%|
|head_pitch_yaw|spectral 0.58|−9.66%|96.79%|110.90%|
|head_yaw_roll|extra 0.57 加局部让位|+5.99%|95.79%|116.55%|
|neck_front|field 投影 0.035 加边肋|−0.19%|95.92%|99.82%|
|neck_rear|field 投影 0.035 加边肋|+0.05%|96.25%|100.70%|

接口与止挡的精确实体对称差小于 0.0013 mm³，量级与坐标浮点量化相当。fit_check.json 记录 40 条紧固轴线与已有插入刀体的新增占位、相邻五对零件合计 110 组姿态的局部刚性间隙筛查。姿态范围来自 P6F seat.xml，旋转中心来自 placement.json。筛查未覆盖整机或连续时间碰撞。

头偏航 +8° 原件的两桥间隙仅约 0.058 mm。交付件已采用 ease.py 对 pitch_yaw 做 0.105 mm 步长的局部运动包络补偿，去除约 0.398 mm³，在 −10° 到 +8° 每 0.25° 的 73 个采样点上最小间隙增至约 0.540 mm。更换偏航桥为最终 p1 后，重读导出 STL 复核，此处 19 个离散点最小间隙为 0.53544 mm。该细节比刚度网格细，两个刚度网格均未分辨出显著变化，不能据此排除局部应力变化。旧试验 clearance.py 的凸包让位过度，明显降低刚度，candidates/relief 不采用。candidates 中有筛选失败档位，勿直接打印该目录。

### 头部硬件运动范围

原初候选在 head_roll/F03_drive_cheek 和 head_yaw/rear_plugs 上分别有约 0.000043 和 0.00351 mm³ 交叠。双精度布尔确认后，yaw_relief.py 通过局部包络切除 2.092 mm³，最终静态间隙回到 0.435 和 0.533 mm。最初直接切掉全扫掠区域的试验（swept_cut.py）使最差刚度仅余约 73%，未采用。

最终候选 p1 在恢复材料之后先扣除嘴叉与驱动耳扫掠域，再从均匀密度进行独立 51 步谱 SIMP，最后对近端和远端分别做距离场让位。双网格最坏组合刚度分别为 95.79% 和 98.62%。实体体积增加 5.99%，闭合空腔复实体化改变了切片内壁及填充。沿用原切片参数，单件耗材估值从 35.762 g 降至 34.861 g。

以 0.5° 步长取滚转 −8° 至 +11°、张嘴 0° 至 30°，2379 个组合中，P6F 与嘴叉或驱动耳相交 414 个，最终候选为 0 个。两件最小间隙分别为 0.4790 mm 和 0.4956 mm。证据见 extra/vp1/gap.npz 与 report.json。局部周件检测中口部舵机壳最小间隙保持 0.2024 mm。离散网格未覆盖连续轨迹和制造误差，装机后要复核实物间隙。

## 复算

在本目录使用项目 CAD Python 环境，依赖已有工程、上一级的 P6G_Sim/P6 静态装配配置和 macOS Accelerate。先编译原生求解器，单线程运行下列命令。硬件或几何库版本变化时布尔三角剖分、求解器排序及网格量化可能造成小幅差异。

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
c=/tmp/microduck-cad-env/bin/python
clang++ -std=c++17 -O3 -dynamiclib spd.cpp -framework Accelerate -o spd.so
$c -B system_base.py
$c -B antecedent.py full
$c -B remap.py
$c -B restore.py
for k in neck_front neck_rear head_pitch_yaw head_yaw_roll head_carrier
do
  $c -B solver.py "$k"
done
for k in head_pitch_yaw head_yaw_roll head_carrier
do
  $c -B solver.py "$k" --spectral
done
$c -B extract.py head_pitch_yaw .58 --spectral
$c -B extract.py head_yaw_roll .63 --spectral
$c -B extract.py head_carrier .27 --spectral
$c -B rails.py
$c -B opened.py
$c -B carrier_space.py
$c -B ease.py
$c -B report.py --before-hardware
$c -B yaw_relief.py
$c -B guarded.py
$c -B extra/rob.py
$c -B extra/improve.py p1 1.02
$c -B extra/publish.py
$c -B report.py
$c -B sweep.py
$c -B carrier_motion.py o49
$c -B fit_check.py
$c -B legacy.py
```
