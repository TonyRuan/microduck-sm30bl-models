# MicroDuck SM30BL 42.3 cm · 步行强化学习试验版

可用于 **MuJoCo 自由基座、平地直行、参考步态上的 PPO 残差学习**。15 轴的控制顺序、模型参数、行走范围、权重和录像均对应本目录。当前策略依赖模拟器提供的真值观测。整机有未解决的装配路径，尚未测量实际舵机响应、供电、脚底摩擦及打印件变形。请勿将动作流直接下发给硬件。

[20 秒回放](results/walk.mp4) · [脚步慢放](results/footwork.mp4) · [模型参数](model/parameters.json) · [训练权重](runs/pilot/policy.zip) · [逐步复验](results/verified.json)

## 复现

以下命令在解压后的本目录运行，使用独立 Python 3.12 环境。训练只需 requirements.txt，完整核验另需 python-fcl，渲染另需视频依赖和可用的 OpenGL 环境。版本记录见 [训练记录](runs/pilot/training.json)。先验证原包，再把自己的输出写进其他目录。

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-cad.txt -r requirements-video.txt
python validate_package.py
python -m control.rl.contract --out mytest/contract.json
python -m control.rl.ppo evaluate --policy runs/pilot/policy.zip --quiet --controllers ppo,teacher --seconds 20 --episodes 1 --cad-guard --out mytest/evaluation --save-stream mytest/ctrl.npz
python verify_walk.py --commands mytest/ctrl.npz --cad-every 20 --output mytest/replay
python full_cad.py --trace mytest/replay.npz --workers 4
python render_walk.py --trace mytest/replay.npz --policy ppo --output mytest/walk.mp4
python -m control.rl.ppo train --seed 47 --steps 8192 --out mytest/retrain
```

也可用 Gymnasium，先导入 `control.rl` 注册环境，再调用 `gymnasium.make("MicroDuckResidualWalk-v0", cad_guard=True, seconds=6.)`。训练默认采用轻量碰撞体和步行范围终止，增加 `--cad-guard` 后每个控制周期末再查一次 CAD。独立验证支持把原始命令按 1 ms 重放逐帧做三角网格检查。换机、不同求解器版本和浮点差异可能积累成不同轨迹。

## 训练口径

- [模型入口](model/scene.xml) 在重力和地面接触下使用浮动基座，没有底座牵引、外力扶正和预设根轨迹。场景自身与 15 轴的位置伺服分开。每次从 stand 关键帧开始，躯干相对 CAD 初态后倾 14°，物理步长 1 ms，50 Hz 发命令，目标变化上限 120°/s。
- 参考控制器为原项目的周期性关节目标加姿态、角速度、质心速度反馈。PPO 学的是每轴 ±0.65° 的有界修正。默认目标速度 0.08 m/s，正速度命令参与评分和观测，参考控制器没有覆盖任意速度的调速能力。零速改用站姿目标。训练与常规多种子测试仅对起始水平速度做每方向 ±0.004 m/s 均匀扰动。
- 观测为 80 维，含相位、重力方向、基座角速度、滤波速度、侧移与高度、偏航、两脚载荷和整底净空、指令速度、关节状态、位置目标与前一动作。动作是 15 维归一化值。精确质心、地面高度及地面力当前取自仿真。实机需要传感器、估计器或蒸馏策略另行替换。
- [训练环境](control/rl/env.py) 的接触与足底观测取自积分后独立副本，修复了 1 ms 的时间错位。原拟合参考反馈保留原先一物理步的时延。重放保存初速。相位奖励区分左右，落脚奖励要求对侧承重、抬起且向前，越界、偏航、低质心、倾倒和其他部位触地分开记录。
- [默认步行范围](model/walk_limits_deg.json) 约束实际姿态。每 20 ms 检查关节角，超界立即结束并报告 walk_envelope 及首个越界轴。嘴部下界允许 −0.15° 数值容差，MJCF 的命令与关节软限位仍从 0° 开始。此范围仅针对当前直行。单独运行 XML 不包含 Python 的保护逻辑。
- 对标称物理行程，以其他轴归零、单轴 1° 取样，[1,222 个姿态中 5 个相交](results/angle_checks.json)，涉及左偏航 +20°、右偏航 +20° 到 +22°、右髋俯仰 −37°。各轴独立全范围随机取 256 个组合时，190 个相交。收窄后另取 [512 个内部样本和 512 个随机角点](results/walk_limits_check.json)，未检出外部运动件相交。抽样不能证明整个连续空间无干涉。
- XML 使用原步行版的简化接触代理和足底接触点。改过的足部位于内腔。精细检查使用本版 242 个几何组件，过滤同一刚体和模组内部。该检查会终止相交回合，不向动力学施加碰撞力。线束弯曲、负载形变、整机合拢路径和自由落体后的碰撞不属于步行验证。

## 结果与不足

种子 47，8,192 个环境步，640 次梯度更新，权重保存后复载。[Gymnasium 和 SB3 测试](results/contract.json)通过。零残差前 140 次控制与原参考命令相符。标称回合从静止起步，未开启详细守卫与开启守卫的 1,000 组命令完全相同。[5 个轻微扰动初速](results/starts/evaluation.json)均完成 20 秒，前移 1.689–1.715 m。

| 20 秒静止起步 | 实测仿真记录 |
| --- | --- |
| PPO 叠加参考 | 前进 1.7167 m，侧移 −5.1 mm，平均 0.0858 m/s，最大相对倾角 7.64° |
| 仅参考 | 前进约 1.678 m，侧移约 −43 mm，说明大部分步行能力已经由参考控制器提供 |
| 前向落脚 | 左 59、右 60，相邻 118 次全部交替。每次摆脚至少前移 13.35 mm，单次整底抬高峰值最小 3.62 mm |
| 全程 CAD | [每 1 ms 检查](results/verified_full_cad.json)，20,001 帧均未检出外部运动件相交。脚以外的部位没有触地 |
| 接触模型 | 负载下接触点平均滑移约 5.97 mm/s。左右整底相对地面最低约 −0.43、−0.42 mm。嘴部软限位最多超出约 0.019° |

[步态事件定义](verify_walk.py)要求某脚法向力低于 1 N 至少 25 ms、整块脚底最高离地不少于 1.5 mm、对侧在该段至少 85% 的时刻承重超过 3 N。向前步另需摆脚前移超过 1 mm。训练奖励在 50 Hz 的较粗采样上计算，报告采用 1 ms 独立重放。

[关节裕量](results/drive.json)显示左右膝各有 31.6% 和 20.1% 的采样达到 0.980665 N·m 限幅，最长连续约 138 和 194 ms。左右脚法向力第 99 百分位约 47 N，单脚瞬时峰值约 246、222 N。冲击峰值对刚体接触参数和步长敏感，不能当作打印件耐久试验。PD 增益、背隙、摩擦和电机热特性都需要实测。

[单因素复测](results/sensitivity.json)固定同一初态，目标 12 秒。只改变下面列出的参数，越出步行范围提前结束。此终止表示离开当前验证区，并不自动意味着跌倒。

| 改动 | 结果 |
| --- | --- |
| 标称、额外 5 ms 延迟 | 都走满 12 秒，分别前移 0.992、0.883 m |
| 额外 10、20 ms 延迟 | 2.34、3.10 秒超界 |
| 剩余扭矩 95%、90%、80% | 走满、2.88 秒超界、0.86 秒超界 |
| 滑动摩擦系数 0.50、0.95 | 3.22 秒超界、走满 |
| 按堵转到空载直线近似限制驱动方向扭矩 | 走满。此曲线仅供敏感性试验，没有使用实物台架曲线 |
| 90% 扭矩、10 ms 延迟、摩擦 0.50 并启用速度限幅 | 2.00 秒超界 |

## 实物称重后怎么重算

[逐件质量和惯量](model/mass_table.json)中打印件用独立切片净重，质心和惯量分布仍按均质实体比例估算。15 颗 SM30BL-C001 A/2 各按 102 g，另计舵盘、轴承、轴套、五金线束和 250 g 的后托盘载荷。试验总重 3.5285 kg。机身和舵盘按[飞特规格图](https://www.feetechrc.com/Data/feetechrc/upload/file/20260622/6391773557722774916658958.pdf)复建。

在 grams.json 填写对象，如 `{"left_foot":41.3,"F02_moving_fork":9.1,"cargo":270}`。这些数只是格式示例。使用 key 会覆盖同类每件的克数，使用 name 可指定单个实例并优先于 key。fasteners 和 wires 代表多组质量，不要用整机五金总重统一覆盖。工具按同一位置与形状重算惯量、双脚静载分配及站姿预载。实际改变电池位置、形状或舵机版本时需要另改几何和质心。

```bash
python calibrate.py --grams grams.json --out mytest/weighed
python -m control.rl.ppo evaluate --scene mytest/weighed/scene.xml --policy runs/pilot/policy.zip --controllers ppo --episodes 1 --seconds 20 --quiet --cad-guard --out mytest/weighed_test
```

以同一安装位置 [分别使用 200、225、250、275、300 g 后载](results/payload.json)，各自重算预载后均完成 12 秒单次试验。复算脚本有 payload_test.py、sensitivity.py、measure_drive.py、check_ranges.py、check_limits.py。首次比对时保留原包，复算会重写对应的 results 文件。

模型由 [Pollen Robotics MicroDuck](https://github.com/pollen-robotics/microduck_rl) 改造，修改机架、关节、壳体与仿真模型以适配 SM30BL。原模型及其衍生三维资产按 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) 分发，详见 [原始许可](licenses/UPSTREAM_MODELS.md) 和 [Apache 2.0](licenses/UPSTREAM_APACHE_2_0.txt)。
