# SM30BL 机器鸭 · 低负荷步态和强化学习

**首台建议保留 42.3 cm 版的原打印厚度、全部 15 轴及脚踝辅助支撑。** 可以先靠站姿和步态减轻关节负担，无需再添传动机构或弹簧。打印强度、装配公差和真实驱动尚未验证。这是平地仿真与训练包，不能将仿真控制序列直接发给舵机。

[原厚度版视频](run/results/stock.mp4) · [轻量版视频](run/results/walk.mp4) · [工况汇总](run/results/summary.csv) · [15 轴明细](run/results/motors.csv) · [60 秒原厚度版记录](run/results/stock_long.json)

![原打印参数版的 MuJoCo 回放](run/results/stock.png)

## 原厚度版改善了多少

同一套 3.518 kg 估重、几何、惯量、接触设置、舵机和地面。旧、新均用自由基座，从各自的双脚站姿静止起步。只改变站姿预载、步行角度窗口及控制。扭矩上限沿用每轴 0.980665 N·m，来自 [SM-30BL-C001 规格](https://ftservo.github.io/ftservo-wiki/products/models/sm-30bl-c001/main/) 12 V 额定负载。饱和表示仿真控制器受到限幅，不能直接换算为真实热余量。

| 20 秒平地 | 旧策略 | 新策略 |
|---|---:|---:|
| 前进距离 | 1.648 m | 1.675 m |
| 末端横向位移 | −78 mm | +15 mm |
| 左膝 / 右膝到达扭矩上限的时间占比 | 33.52% / 25.59% | 1.25% / 0.69% |
| 左膝 / 右膝最长连续达限 | 162 / 198 ms | 11 / 4 ms |
| 左膝 / 右膝均方根扭矩 | 0.675 / 0.656 N·m | 0.538 / 0.462 N·m |
| 至少一轴达限的时间占比 | 64.78% | 5.26% |
| 15 轴扭矩均方和 | 2.607 N²·m² | 1.921 N²·m² |
| 颈俯仰均方根扭矩 | 0.510 N·m | 0.528 N·m |
| 相对起步姿势最大倾角 | 8.03° | 5.02° |
| 最大偏航角 | 8.54° | 10.88° |
| 每次摆脚的全脚掌最大离地高度中位数，50 Hz | 13.58 mm | 7.61 mm |

全轴扭矩均方和下降约 26%，该指标不等同于电池耗电或温升。峰值仍碰到限幅，压力较大的部位已包括右踝和颈部。原厚度版左踝在落地制动时有 1 ms 的角速度约为 7.77 rad/s，略高于工程的标称空载转速假设 7.64 rad/s，扭矩方向与转动方向相反。落地反驱和峰值电流需实测。降低抬脚高度有助于平地行走，对门槛或不平地面不利。

## 改动细节

1. 旧轻量版左膝达限的采样几乎都在该脚承重时。只改外壳重量难以解决落地初段的扭矩峰值。将左髋俯仰、膝、踝的站姿从 0°、0°、14° 改为 −10°、−20°、4°，右侧符号相反。保持脚掌位姿和躯干倾角，髋部升高约 12.5 mm，膝仍弯约 52°。原厚度版双膝站立平均扭矩从约 0.530 降到 0.410 N·m。静态左踝负担有所上升。这些是仿真坐标，不是舵机出厂零位指令。
2. 六个腿部俯仰轴的[步行角度窗口](run/limits.json)按站姿同量平移，没有扩大窗口跨度，未改机械限位。新轨迹超出旧窗口，因此另做了[空间抽样](stance/shifted.json)和实际运动逐毫秒相交检查。该窗口用于平地步行，其他动作需重新验碰。
3. 用 CMA-ES 搜索双腿参考轨迹的节奏、幅度、相位和躯干反馈。按 1 ms 统计全轴扭矩、触顶时长和角度，同时考核两脚交替、离地、滑移、前进及方向。左右有轻微配重差，另加小幅双膝修正。扭簧仅作对照，没有纳入交付模型。
4. 用 3.386 kg 轻量模型训练 PPO，在 50 Hz 参考动作上学习每轴最多 ±0.65° 的位置修正。加入限幅前需求、达限时间和全轴扭矩平方惩罚。种子 74 共训练 8192 步，从[四个检查点](run/results/checkpoints.json)中选取第 2048 步，兼顾两种扭矩上限下的步行完成度、横移和负荷。将同一权重迁移到原厚度版，另调膝偏置。**主要改善来自站姿和参考轨迹。** 轻量版只用新参考动作，任一轴达限约 5.02%，加 PPO 后约 4.97%。当前策略仍依赖仿真真值和参考动作。
5. 原打印厚度指现有 fit_42 四件式前脸和原切片参数。轻量方案使用上一轮约 20 g 的一体面板和分区切片，保留髋桥和两脚原参数。两者使用不同网格、质量、预载和膝偏置。未将后续 18 g 浮雕试验件计入，也未修改原打印发行包。

## 还剩哪些限制

| 仿真工况 | 结果 |
|---|---|
| 原厚度版连续 60 秒 | 5.236 m，横移 −16 mm，左右 184 / 183 次前移落脚，366 次相邻交替 |
| 轻量版连续 60 秒 | 4.994 m，横移 −56 mm，同样交替 366 次 |
| 原厚度版上限降低 10% | 20 秒 1.655 m，任一轴达限 28.57%，左膝 14.48% |
| 轻量版上限降低 10% / 20% | 都走满 20 秒，任一轴达限 18.55% / 46.35% |
| 轻量版，默认参数，固定指令延迟 10 ms | 第 13.46 秒触发右膝步行角度边界 |
| 轻量版，专用延迟参数，固定延迟 10 ms | 周期由 320 调到 338 ms，双膝修正由 −0.48° 调为 −0.84°。20 秒前进 1.674 m，横移 7 mm，任一轴达限 8.43% |
| 轻量版，同一专用参数用在 0 / 15 ms | 20 秒末横移 −182 / +233 mm，不能当成自适应延迟补偿 |

[扭矩、摩擦、延迟与起步扰动对照](run/results/sensitivity.json) · [延迟参数复核](run/results/delay_recheck.json) · [轻量版长测](run/results/long.json) · [原厚度版九成限幅](run/results/stock_r90.json)

20 秒标称两套模型及轻量 10 ms 补偿工况，均用保存的控制量逐毫秒独立回放，角度和实际扭矩数值一致。原厚度版与轻量版各有 117 次前移落脚，前后相邻全部交替。回放以整只脚掌离地至少 1.5 mm、卸载至少 25 ms、对侧大部分时间承重和前摆超过 1 mm 验证。1 kHz 原厚度版抬脚中位数 8.13 mm，与上表控制频率采样的 7.61 mm 略有差别。上表达限率始终取 1 kHz 实际施加力矩。

[原厚度回放](run/results/stock_replay.json) · [轻量回放](run/results/replay.json) · [延迟回放](run/results/delay_replay.json) · [原厚度 CAD](run/results/stock_cad.json) · [轻量 CAD](run/results/walk_cad.json) · [延迟 CAD](run/results/delay_cad.json)

三项 20 秒工况分别检查 20,001 个姿态，未检出纳入检查的跨刚体三角面相交。沿用旧工程对同刚体、同模组内部等配对的排除。动力学沿用已排除两对后托与髋桥凸包误碰的模型。60 秒工况检查仿真接触和步行角域，未做全程精细 CAD 复查。未覆盖线束和工具空间、打印翘曲、齿隙、实际碰撞柔性、供电压降、持续发热或跳跃。模型以 250 g 预留电池电控。参考周期、配重和延迟用例参与了调参，长测为相同起点续跑。验证只支持平地步行结论。

## 复现与训练

完整解压后，在项目根目录配置 Python 3.12。仅运行和训练使用 requirements.txt。CAD 检查另装 requirements-cad.txt，视频另装 requirements-video.txt 并提供 OpenGL。

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r fit_42/training/requirements.txt
cd duck_torque/run
python walk.py --stock --policy policy.zip --seconds 20 --trace mytest/stock.npz
python walk.py --policy policy.zip --seconds 20 --trace mytest/light.npz
python walk.py --delay-preset --lag 10 --policy policy.zip --trace mytest/lag.npz
python replay.py --scene original.xml --commands mytest/stock.npz --output mytest/check
python walk.py --train --stock --steps 8192 --out mytest/stock_train
python walk.py --train --steps 8192 --out mytest/light_train
```

原厚度版用 [original.xml](run/original.xml)、[stock.json](run/stock.json) 和 [policy.zip](run/policy.zip)。轻量版用 [scene.xml](run/scene.xml)、[reference.json](run/reference.json) 和同一权重。去掉 --policy 即仅运行参考步态。Python 调用时使用 walk.TorqueWalk，原厚度版显式传 scene 和 parameters 两个参数。命令行 --stock 已处理。模型网格与依赖在包内相对路径下，请勿单独挪动 XML。

```sh
python -m pip install -r ../../fit_42/training/requirements-cad.txt -r ../../fit_42/training/requirements-video.txt
python ../check_motion.py mytest/stock.npz 4
python video.py --scene original.xml --trace mytest/stock.npz --policy ppo --output mytest/stock.mp4
```

原始模型 © [Pollen Robotics](https://github.com/pollen-robotics/microduck_rl)。改动包含适配 SM30BL 的网格、质量、站姿和仿真控制。改编网格按 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) 授权，保留原始模型与软件许可。
