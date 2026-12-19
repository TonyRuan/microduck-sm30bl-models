# 站立平衡与低速指令跟踪

从解压后的仿真包根目录运行下列命令。训练使用 CPU 版 MuJoCo 和 Stable-Baselines3 PPO。每次重置都加载名为 `stand` 的自由基座站姿，双脚承重、躯干后倾约 14°。下面的示例每个回合持续 8 秒。

## 启动与复测

```bash
python -m training.ppo train --task balance --cad-guard --steps 4096 --seed 7 --output runs/balance
python -m training.ppo evaluate --task balance --cad-guard --policy runs/balance/policy.zip --seed 91 --episodes 3 --output runs/eval
```

已有权重可继续训练。随包的 `pretrained/balance.zip` 是本机运行获得的站立策略，用相同的 62 维观测与 15 维动作即可载入。

```bash
python -m training.ppo train --task balance --cad-guard --resume training/pretrained/balance.zip --steps 4096 --seed 17 --output runs/continue
python -m training.ppo evaluate --task balance --cad-guard --policy training/pretrained/balance.zip --seed 91 --episodes 3 --output runs/check
```

省略 `--cad-guard` 可用 MuJoCo 碰撞代理更快地采样。启用时，环境在每个 20 ms 控制周期结束后，按模拟中实际达到的 15 个关节角检查整机 CAD 表面，记录相交的零件名并结束该回合。两个控制采样点之间的接触、材料变形和接触反冲由 MuJoCo 的简化碰撞模型近似。

可选的 `track` 环境沿地面全局 +X 方向跟踪默认 0.05 m/s 的指令。在 Python 中，可对 `reset(options={"command_m_s": 0.03})` 指定本回合的指令，允许范围为 −0.10 至 +0.10 m/s。

```bash
python -m training.ppo train --task track --cad-guard --steps 32768 --output runs/track
python -m training.ppo evaluate --task track --cad-guard --policy runs/track/policy.zip --output runs/track_eval
```

## 环境接口

```python
import numpy as np
from training.env import MicroDuckEnv

env = MicroDuckEnv(task="balance", perturbations=False, cad_guard=True)
obs, info = env.reset(seed=7)
for _ in range(100):
    obs, reward, terminated, truncated, info = env.step(np.zeros(15, dtype=np.float32))
    if terminated or truncated:
        break
env.close()
```

也可由 Gymnasium 注册入口创建同一环境，例如 `gymnasium.make("training:MicroDuckSM30BL-v0", task="balance")`。

每个动作周期执行十个 0.002 s 物理步。动作顺序由 `env.joint_names` 读取，本模型为左髋偏航、左髋侧倾、左髋俯仰、左膝、左踝、颈俯仰、头俯仰、头偏航、头横滚、嘴、右髋偏航、右髋侧倾、右髋俯仰、右膝、右踝。符号遵循 XML 中各关节自身的轴，左右对称动作应核对镜像符号。

动作分量为 [−1, +1]，给出相对于参考站姿的角度偏移。零动作保留参考控制量中的重力预加载。位置目标先截到模型的关节限位，加预加载后再截到驱动器控制范围。命令的最大变化速度为 120°/s；模型内的 A/2 每轴扭矩上限为 0.980665 N·m。命令速率是训练所选的控制器参数，轴承受外力时的实际角速度由动力学积分决定。

| 左右腿各轴及头颈 | balance 偏移幅度 | track 偏移幅度 |
| --- | ---: | ---: |
| 髋偏航 / 侧倾 / 俯仰 | 3° / 4° / 6° | 5° / 6° / 15° |
| 膝 / 踝 | 8° / 6° | 20° / 12° |
| 颈俯仰 / 头俯仰 / 头偏航 / 头横滚 | 3° / 4° / 4° / 3° | 相同 |
| 嘴 | 6°，闭合端按机械限位截取 | 相同 |

## 62 维观测

下表使用 Python 半开区间，角量在代码中以弧度表示。输出为 `float32`，各通道在表中缩放后统一截到 ±10。

| 下标 | 内容 | 缩放或单位 |
| --- | --- | --- |
| 0:3 | 全局竖直向上的方向，在躯干 IMU 坐标系表达 | 单位向量 |
| 3:6 | IMU 陀螺仪三轴角速度 | 除以 4 rad/s |
| 6:9 | 全身质心的世界坐标速度，相邻控制周期差分 | 除以 0.5 m/s |
| 9 | 质心比重置时的高度差 | 除以 0.1 m |
| 10:12 | 地面 XY 位置相对本任务目标的误差 | 除以 0.2 m |
| 12:14 | 左右脚底代理与地面的法向反力 | 除以整机重量 |
| 14 | 本回合的全局前进速度指令 | 除以 0.1 m/s |
| 15:17 | 躯干 +X 轴在地面上的朝向 | cos、sin |
| 17:32 | 关节实际角度相对站姿的偏移 | 除以对应任务的动作幅度 |
| 32:47 | 15 轴实际角速度 | 除以 6 rad/s |
| 47:62 | 已施加给位置伺服的指令相对参考控制量的偏移 | 除以对应动作幅度 |

质心速度、地面坐标、基座朝向和两脚反力均来自仿真状态。迁移到实物时，这些量需要传感器或估计器。环境不会向实物控制器发送指令。

## 奖励、扰动与评估

站立任务依据参考倾角、固定位置、低质心速度、参考高度及双脚接触给分。跟踪任务把一半的正奖励分配给速度跟踪，还考核沿目标轨迹的位置误差、姿态与高度。两种任务均扣除指令突变、归一化扭矩与承重脚在地面上的滑动。机器人过度倾斜（相对参考重力方向超过 50°）、质心降到初始高度的 63% 以下、其他身体代理承重触地，或触发已开启的 CAD 检查，都会终止回合；达到时长进入时间截断。

默认扰动由 `reset(seed=...)` 控制。初始水平基座速度在 ±0.015 m/s 内，绕水平轴的初始角速度在 ±0.025 rad/s 内。训练时水平推力区间为 1.5–4 N，作用于躯干质心，持续 0.08–0.14 s；首次在 0.90–1.80 s 发起，其后间隔 1.50–3.00 s。`--quiet` 或 `perturbations=False` 可复测无扰动的 CAD 站姿。

`evaluate` 用相同种子对照零动作、均匀随机动作和载入的确定性 PPO 策略。输出含持续时间、是否完成时限、倾角、质心位移、前进速度、双脚/单脚接触比例、足底滑移和关节峰值扭矩。判断是否形成步态时，需要同时看交替支撑、足底滑移、速度跟踪和跌倒情况。单次身体前移也可能来自俯仰或足底打滑。

## 随包策略的实测结果

站立策略先在最终 MJCF 上以种子 7 训练 32,768 个控制步，再以种子 17 开启 CAD 检查继续训练 4,096 步，共 36,864 个控制步。两个阶段分别执行了 2,560 次和 320 次 Adam 参数更新。用于继续训练的指令如下。[训练记录及权重哈希](pretrained/training_record.json)

```bash
python -m training.ppo train --task balance --steps 32768 --seed 7 --output runs/fast
python -m training.ppo train --task balance --cad-guard --resume runs/fast/policy.zip --steps 4096 --seed 17 --output runs/guarded
```

三个未用于训练的种子 91、92、93 分别进行最长 8 秒的扰动评估，三种控制器共用每个种子的初始扰动与外力序列。统计使用相同的完整 CAD 检查。[各回合轨迹指标和接触件名](pretrained/evaluation.json)

| 控制器 | 完成 8 秒 | 存续时长均值 | 累计回报均值 |
| --- | ---: | ---: | ---: |
| 零动作，保持站姿预加载 | 0/3 | 4.73 s | 233.44 |
| 均匀随机动作 | 0/3 | 2.95 s | 112.47 |
| 随包 PPO | 2/3 | 6.28 s | 311.59 |

PPO 的第三回合在 2.84 s 被左髋侧倾舵机固定座与躯干支架发生的 CAD 相交终止。三个回合中，策略均保持双脚有载接触。零动作的三个回合同样由该局部相交终止；均匀随机基线的三个回合均因倾角过大结束。样本量较小，结果用于检查训练闭环及此组扰动下的行为。

另对 `track` 任务做了独立的 32,768 步快速训练。三个 8 秒评估均完成，但两脚一直承重，接触标志从未切换，0.05 m/s 前进指令的速度均方根误差约 0.05 m/s。该实验未形成交替迈步。[指令跟踪短训练记录](benchmarks/track_smoke.json)

可复跑 `python -m training.check_contract --policy training/pretrained/balance.zip --output runs/contract.json`，检查 Gymnasium 和 SB3 接口、同种子重放、扭矩与命令速率限制，以及 CAD 相交后终止和权重回读。[接口检查结果](pretrained/contract.json)
