# 十五轴步态强化学习

从步行仿真包根目录运行命令。环境在 50 Hz 控制周期内用 MuJoCo 推进自由浮动的整机；物理子步数按模型步长自动计算。PPO 在闭环步态参考之上学习 15 个关节目标角修正量。将动作设为全零即可回放参考控制器。随包装有参考控制参数和 PPO 权重。

```bash
python -m control.rl.ppo train --steps 8192 --seed 7 --out runs/learn
python -m control.rl.ppo evaluate --policy runs/learn/policy.zip --seconds 20 --seed 81 --episodes 3 --out runs/held_out
```

可以用 `--scene` 指定 MJCF 场景，`--parameters` 指定参考控制器参数，`--speed` 改变奖励的前进速度指令（默认 0.05 m/s），`--resume` 载入已有 PPO 权重接着训练。目标速度作为观测提供给策略；默认权重在一个指令速度下训练，多速度泛化还需要专门训练和评估。开启 `--cad-guard` 后，每次执行完动作均检查整机三角网格，一旦相交即结束回合。运行时会加载包内的 CAD 网格和关节顺序，外部 MJCF 应与这份几何相符。

```python
import gymnasium as gym
import control.rl
import numpy as np

env = gym.make("MicroDuckResidualWalk-v0", seconds=8, cad_guard=True)
obs, info = env.reset(seed=81)
for _ in range(400):
    obs, reward, terminated, truncated, info = env.step(np.zeros(15, dtype=np.float32))
    if terminated or truncated:
        break
env.close()
```

| 接口 | 定义 |
| --- | --- |
| 动作 | 15 维，闭区间 [−1, 1]；默认每维代表相对参考控制的 ±2°。参考与修正相加后统一执行位置范围和 120°/s 目标变化率限制。每轴所受扭矩由 MJCF 执行器限制。 |
| 观测 0–19 | 下标 0–1 为步态时钟的正弦与余弦，2–4 为躯干坐标中的竖直方向，5–7 为基座角速度，8–10 为滤波后的全身质心速度，11–12 为横向位置和质心高度变化，13–14 为机头航向的正弦与余弦，15–16 为左右脚承重，17–18 为左右整只 CAD 脚掌最低点离地高度，19 为前进速度指令。 |
| 观测 20–79 | 每组 15 维，依次为关节角相对双足初始站姿的偏移、关节速度、当前伺服目标相对初始预载的偏移、上一个归一化修正动作。角度状态均按弧度计算。归一化见 [环境源码](env.py)。 |
| 奖励 | 沿 +X 的运动和速度跟踪、单脚承重时另一脚的实际离地、与节律同步的足底载荷差、合格交替落脚、保持姿态。落脚奖励要求整脚最高净空达到 1.5 mm、离地至少 40 ms，且该脚向前超过 1 mm。承重接触点的切向滑速、横移和修正动作的幅度与突变均有代价。 |
| 重置与结束 | 同种子重置可复现；默认初始水平速度在每轴 ±0.004 m/s 内均匀抽样。可用 `--quiet` 固定零初速，或 `env.reset(options={"initial_velocity_xy":[0.,0.]})` 直接指定。倾斜或偏航过大、质心过低、足底之外的构件受地面支撑或启用的 CAD 检查报相交，会结束回合。 |
| 评估 | 同一初态比较参考控制、PPO 修正、均匀随机修正和固定站姿控制。报告列出实际前进、分侧合格步数、相邻异侧落脚数、足底 CAD 高度、峰值姿态偏转、加权接触点滑速和限幅结果。在控制步采样的 RL 指标分辨率为 20 ms；主包的独立足底核查可按每个物理子步回放。 |

质心速度、航向、足底反力和完整 CAD 足底净空来自仿真状态。迁移到实物时需要传感器或状态估计。该环境的步态参考由动力学搜索得到，PPO 的作用是学习对参考动作的小幅修正。

## 随包策略的实测结果

PPO 从随机初始化的残差网络开始，以种子 7 在上述自由基座环境运行 8,192 个真实训练转换，执行了 640 次梯度更新。训练回合时长 6 秒，验证时延长到 20 秒。输出权重重新载入后，确定性首步动作一致。零残差与单独运行的闭环参考在连续 140 步的 MuJoCo 自由基座状态上，最大误差低于 1×10⁻¹²。[训练记录](pretrained/training.json) · [训练权重](pretrained/policy.zip) · [Gymnasium、SB3 与执行器限幅复核](pretrained/contract.json)

| 相同的三个初始扰动，种子 81–83 | 完成 20 秒 | 向前位移 | 合格的向前落脚数 |
| --- | ---: | ---: | ---: |
| 闭环步态参考，零修正 | 3/3 | 1.767–1.769 m | 119 / 119 / 119 |
| PPO 步态修正 | 3/3 | 1.699–1.713 m | 114 / 117 / 114 |
| 均匀随机修正 | 0/3 | −0.093 至 0.114 m，提前终止 | 20 / 14 / 9 |
| 固定站姿 | 3/3 | 小于 1 mm | 0 / 0 / 0 |

控制周期样本中的合格落脚要求整脚真正离地并向前超过 1 mm。受扰三回合的 PPO 平均累计回报为 626，参考控制为 671。PPO 的这轮训练验证了权重更新、重新载入和实际行进。PPO 平均前进速度约 0.085 m/s，高于 0.05 m/s 指令，速度跟踪仍有偏差。参考控制在这批回合的步数和总回报更高。[四种控制的逐回合记录](pretrained/evaluation.json)

零初始扰动下，PPO 20 秒前进 1.708 m，左右脚分别出现 56 与 60 次合格向前落脚。单个回合的承重接触点平均滑速为 3.52 mm/s，头部所在躯干相对初始姿态的最大偏角为 7.53°。该回合保存了完整的 1,000×15 个有效舵机目标，可由独立物理核查脚本按原始 1 ms 子步回放。[零初速策略与参考对照](pretrained/nominal/evaluation.json) · [逐帧输入流](../../results/ppo_commands.npz)

```bash
python -m control.rl.ppo evaluate --policy control/rl/pretrained/policy.zip --seconds 20 --episodes 1 --quiet --controllers ppo,teacher --save-stream runs/ppo_commands.npz --out runs/nominal
python -m control.rl.contract --out runs/rl_contract.json
```

另外把同一组 20 秒测试在每个控制步开启 242 件 CAD 表面相交检查。PPO 和参考控制各 3 个回合共 6,000 个动作终点均通过。该项检查按离散姿态采样。[精细 CAD 扰动复验](pretrained/cad_heldout/evaluation.json)

对零初速的 PPO 策略，在第 4 秒向躯干质心横向施力 0.12 秒。分别施加 +1.5、+3、−3、+5 N，四次均走满 12 秒，最终前进 0.844–0.989 m。此组横推用 MuJoCo 碰撞，由不同方向和强度的独立仿真组成。[横推试验](pretrained/pushes.json)

```bash
python -m control.rl.ppo evaluate --policy control/rl/pretrained/policy.zip --seconds 20 --episodes 3 --controllers ppo,teacher --cad-guard --out runs/guarded
python -m control.rl.push_check --policy control/rl/pretrained/policy.zip --out runs/pushes.json
```
