# MicroDuck SM30BL 42.3 cm · 步行强化学习试验版

可用于 **MuJoCo 自由基座、平地直行、参考步态上的 PPO 残差学习**。15 轴的控制顺序、模型参数、行走范围、权重和录像均对应本目录。当前策略依赖模拟器提供的真值观测。本版使用 fit_42 的装配几何、切片估重、重新计算的惯量和站立预载。尚未测量实际舵机响应、供电、脚底摩擦及打印件变形。请勿将动作流直接下发给硬件。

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
python -m control.rl.ppo train --seed 7 --steps 8192 --out mytest/retrain
```

也可用 Gymnasium，先导入 `control.rl` 注册环境，再调用 `gymnasium.make("MicroDuckResidualWalk-v0", cad_guard=True, seconds=6.)`。训练默认采用轻量碰撞体和步行范围终止，增加 `--cad-guard` 后每个控制周期末再查一次 CAD。独立验证支持把原始命令按 1 ms 重放逐帧做三角网格检查。换机、不同求解器版本和浮点差异可能积累成不同轨迹。

## 训练口径

- [模型入口](model/scene.xml) 在重力和地面接触下使用浮动基座，没有底座牵引、外力扶正和预设根轨迹。场景自身与 15 轴的位置伺服分开。每次从 stand 关键帧开始，躯干相对 CAD 初态后倾 14°，物理步长 1 ms，50 Hz 发命令，目标变化上限 120°/s。
- 参考控制器为原项目的周期性关节目标加姿态、角速度、质心速度反馈。PPO 学的是每轴 ±0.65° 的有界修正。默认目标速度 0.08 m/s，正速度命令参与评分和观测，参考控制器没有覆盖任意速度的调速能力。零速改用站姿目标。训练与常规多种子测试仅对起始水平速度做每方向 ±0.004 m/s 均匀扰动。
- 观测为 80 维，含相位、重力方向、基座角速度、滤波速度、侧移与高度、偏航、两脚载荷和整底净空、指令速度、关节状态、位置目标与前一动作。动作是 15 维归一化值。精确质心、地面高度及地面力当前取自仿真。实机需要传感器、估计器或蒸馏策略另行替换。
- [训练环境](control/rl/env.py) 的接触与足底观测取自积分后独立副本，修复了 1 ms 的时间错位。原拟合参考反馈保留原先一物理步的时延。重放保存初速。相位奖励区分左右，落脚奖励要求对侧承重、抬起且向前，越界、偏航、低质心、倾倒和其他部位触地分开记录。
- [默认步行范围](model/walk_limits_deg.json) 约束实际姿态。每 20 ms 检查关节角，超界立即结束并报告 walk_envelope 及首个越界轴。嘴部下界允许 −0.15° 数值容差，MJCF 的命令与关节软限位仍从 0° 开始。此范围仅针对当前直行。单独运行 XML 不包含 Python 的保护逻辑。
- [单轴全行程扫描](results/angle_checks.json) 每 1° 取样，1,222 个姿态中有 1 个触发相交检查，即左髋偏航 +20° 时的横滚驱动板与腰梁。全行程随机组合 256 次有 189 次触发。另对关键轴每 0.1° 做局部实体检查，后插头包络在左偏航约 −15.5°、右偏航约 +14.5° 与腰梁有极小交叠。不要放开训练范围。收窄后 [512 组内部姿态和 512 组随机边界组合](results/walk_limits_check.json) 均未检出相交。采样不覆盖全部连续空间。
- 重新生成 16 个碰撞网格，保留原足底采样点和简化动力学的接触配对。独立三角面检查使用 281 组几何，含 144 颗端口螺杆、托架与面板五金及后载占位，筛查 35,646 对不同刚体且不同模组的组件。训练中的 CAD 检查只触发终止。动力学由 MuJoCo 的简化碰撞形状决定。另对 [1,056 对模组内部运动件](results/internal_pairs.json) 每 0.5° 扫描，无相交记录。脚底与地面接触、柔性线束、机架变形和紧固预载不在三角面检测中。
- 同一刚体也纳入的[零位布尔检查](results/static_extended.json)有 23 个微小贴面交叠，最大约 0.00272 mm³，均保留在报告里。标称刚体模型无法预测打印实物的配合精度。偏航桥对单向载荷的刚度下降，训练模型没有模拟该柔性。

## 本轮训练与验证

从同一参考控制器起步，分别按[种子 7、47、71](results/training_seeds.json)重新训练，每次 8,192 步、640 次梯度更新，保存后复载。在静止起步的 20 秒测试中，按时长、50 Hz 落脚是否完全交替、累计回报依次筛选，交付种子 7 的权重。这个回合参与选模。另用初速扰动种子 118 至 122 复核。[Gymnasium 和 SB3 接口检查](results/contract.json)通过。零修正时前 140 次控制与原参考一致。启用 CAD 检查后 1,000 组控制命令与普通评估完全一致。

| 检查 | 结果 |
| --- | --- |
| 静止起步，20 秒 | 前移 1.5631 m，侧移 +24.2 mm，均速 0.0782 m/s。相对起步最大倾角 7.66°，最大绝对偏航 21.0°，结束偏航 +6.59° |
| 交替落脚 | 左 59、右 60，连续 118 次换脚。每次摆脚向前至少 11.31 mm，整底最大离地高度的最小值为 3.74 mm |
| [仅参考控制器](runs/pilot/test/evaluation.json) | 前移 1.607 m，侧移 +32.5 mm。参考控制器本身已能走，PPO 仅做小幅修正，前移距离有所减少 |
| [5 个轻微初速扰动](results/starts/replay.json) | 均走满 20 秒并交替落脚 119 次，前移 1.570–1.583 m，每 100 ms 抽查 CAD 一次 |
| [标称轨迹每 1 ms 检查](results/verified_full_cad.json) | 共 20,001 帧，未检出跨模组运动件表面相交，无脚以外的部位触地 |
| [运动件余隙](results/clearance.json) | 机械零位、每 0.1 秒和各轴极值共 228 个姿态，最小采样间隙约 0.422 mm，出现在偏航桥与躯壳之间 |
| 接触模型 | 承重接触点平均滑移 5.58 mm/s。软接触下足底最低约 −0.41 mm，嘴部软限位最大越界 0.015° |

[步态事件](verify_walk.py)要求摆脚法向力低于 1 N 至少 25 ms、整底最高离地不少于 1.5 mm，对侧在至少 85% 的摆动时段承重超过 3 N，摆脚自身前移超过 1 mm。标称回合 119 次中有 98 次落脚点超过另一脚。其余为跟进短步。训练按 50 Hz 统计，可能漏记短步，见[原始评估](results/starts/evaluation.json)。以上交替次数使用 1 ms 独立回放。可用 repeat_starts.py 复算 5 个初速回合。

[驱动裕量](results/drive.json)显示左右膝分别有 30.9% 和 25.9% 的采样达到 0.980665 N·m 限幅，最长连续 141 和 197 ms。左右脚法向力第 99 百分位约 49.2、46.6 N，瞬间峰值约 221、212 N。刚体冲击依赖接触参数和积分步长，实物连续出力、热性能及冲击强度仍需量测。

## 敏感性

用相同权重、相同静止初态分别跑了 [12 秒](results/sensitivity.json) 和 [20 秒](results/sensitivity20.json)。表中为 20 秒结果。每项只有一个起点，不能据此推算可接受的延迟上限。训练脚本默认不注入总线延迟，额外延迟是每次下发目标后延长上次命令的时间。

| 工况 | 终止原因或位移 |
| --- | --- |
| 额外 5、10、20 ms | 5 ms 在 19.32 秒偏航超过 0.75 rad。10 ms 完成，前移 1.127 m。20 ms 在 3.22 秒左膝越出步行范围 |
| 扭矩上限为标称的 95%、90%、80% | 95% 完成，前移 1.512 m。90% 在 8.06 秒偏航越界。80% 在 0.84 秒左髋俯仰越界 |
| 摩擦系数 0.50、0.95 | 都完成，前移 1.147、1.597 m |
| 堵转到空载线性近似限速 | 完成。曲线为估算，未测台架 |
| 90% 扭矩、额外 10 ms、摩擦 0.50 和近似限速同时启用 | 1.34 秒左膝越界 |

可用 `python sensitivity.py --seconds 20 --out mytest/sensitivity20.json` 复算。后续应优先测实际负载下的指令延迟、可用扭矩、足底摩擦和双髋刚度。标称运动未失稳只覆盖当前条件。

## 实物称重后怎么重算

[逐件质量和惯量](model/mass_table.json)中打印件用独立切片净重，质心和惯量分布仍按均质实体比例估算。15 颗 SM30BL-C001 A/2 各按 102 g，另计舵盘、轴承、轴套、五金线束和 250 g 的后托盘载荷。试验总重 3.5176 kg。机身和舵盘按[飞特规格图](https://www.feetechrc.com/Data/feetechrc/upload/file/20260622/6391773557722774916658958.pdf)复建。

在 grams.json 填写对象，如 `{"left_foot":41.3,"F02_moving_fork":9.1,"cargo":270}`。这些数只是格式示例。使用 key 会覆盖同类每件的克数，使用 name 可指定单个实例并优先于 key。fasteners 和 wires 代表多组质量，不要用整机五金总重统一覆盖。工具按同一位置与形状重算惯量、双脚静载分配及站姿预载。实际改变电池位置、形状或舵机版本时需要另改几何和质心。

```bash
python calibrate.py --grams grams.json --out mytest/weighed
python -m control.rl.ppo evaluate --scene mytest/weighed/scene.xml --policy runs/pilot/policy.zip --controllers ppo --episodes 1 --seconds 20 --quiet --cad-guard --out mytest/weighed_test
```

以同一安装位置 [分别使用 200、225、250、275、300 g 后载](results/payload.json)，各自重算预载后均完成 12 秒单次试验。复算脚本有 payload_test.py、sensitivity.py、measure_drive.py、check_ranges.py、check_limits.py。首次比对时保留原包，复算会重写对应的 results 文件。

模型由 [Pollen Robotics MicroDuck](https://github.com/pollen-robotics/microduck_rl) 改造，修改机架、关节、壳体与仿真模型以适配 SM30BL。原模型及其衍生三维资产按 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) 分发，详见 [原始许可](licenses/UPSTREAM_MODELS.md) 和 [Apache 2.0](licenses/UPSTREAM_APACHE_2_0.txt)。
