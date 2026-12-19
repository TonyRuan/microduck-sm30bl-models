# P6 强化学习仿真环境

在本目录运行。环境只读 P6 包内的动力学模型、步态和起身指令，无实机通信接口。基础环境不需要 PyTorch。下列命令的工作目录是 `P6/rl`。

```bash
python -m pip install -r ../simulation/requirements.txt
python selftest.py --out results.json
```

训练示例另需 Stable-Baselines3。第一条训练命令做一次 256 步的接口测试，第二条示范如何持续训练并保存权重。训练总步数会向上取整到 256 的整数倍。

```bash
python -m pip install stable-baselines3==2.9.2
python train.py --task getup --randomize
python train.py --task walk --steps 65536 --save walk_trial
```

## 使用视频中的 P6B

加上 `seat=True` 选择二次调过的动作与三处承力面的弹性模型。默认 `seat=False` 保留原始 P6 数值限位基线。两者的 15 轴动作顺序相同，指令库与惯量不同，不要混用。仅加载 seat.xml 会沿用数值限位，必须使用环境或 probe/seat.py 中的单向接触模型。超过旧窄棱接触阈值会终止环境并扣分。实际接触刚度和撞击响应仍需标定。

```bash
python selftest.py --seat --out seat_test.json
python train.py --task getup --randomize --seat
```

[新版自测](seat_test.json) 与 [PPO 接口日志](seat_ppo.txt) 均已运行。零残差验证保持原库指令，随机扰动表现见[整体验证](../README.md)。学习到的残差需要重新执行运动和几何审查。

## 如何使用

```python
from duck_env import DuckEnv
import numpy as np

env = DuckEnv(task="getup", reference=True, randomize=False, seat=True)
obs, meta = env.reset(seed=42, options={"entry": "back"})
for _ in range(env.horizon):
    obs, reward, terminated, truncated, info = env.step(np.zeros(15, np.float32))
    if terminated or truncated:
        print(info)
        break
env.close()
```

- `walk` 从站立过渡至行走。参考步态用 1 秒渐变和 0.6 秒准备，之后调用 P6 的 Walk 控制器。
- `getup` 每次随机选择一个入口，也可以将 task 直接指定为某个入口。ff、fb、fl、fr 对应前、后、左、右方向的倾斜释放，prone、back、left、right 对应俯卧、仰卧、左侧卧、右侧卧。控制器从释放时就参与动作，不跳过落地阶段，回合中不重置姿态。
- 每 20 ms 提交 15 维动作，范围为 −1 到 1，顺序与 P6 XML 一致。每 1 ms 调用 core.limit，按运动方向限制扭矩，名义上限 0.980665 N·m，速度参数 73 rpm。接触可反拖舵机，不能把速度参数当成实测速度保证。
- 默认每个动作在步态或起身控制器的目标上叠加最多 ±6°。全零动作复现参考。用 `reference=False` 或训练参数 `--direct` 可关闭参考，动作改为对上次指令的角度增量。两种模式均裁剪到 XML 的 actuator 控制范围。
- `randomize=True` 每回合随机采样电池 200、225、235、250、275 或 300 g，摩擦系数 0.55–0.9，扭矩上限比例 0.9–1，控制延迟 0–7 ms。跌倒入口另加俯仰和滚转各 ±2°。可在 reset 的 options 分别覆盖 grams、mu、ratio、lag、pitch、roll。更换电池质量会重新计算相应惯性参数。

## 观测和评分

77 维浮点观测按以下顺序拼接，最终范围限制在 ±10。训练时使用了仿真提供的高度、速度和触地力，迁移实物前需要传感器或状态估计替代。

|位置，含首尾|含义|
|---|---|
|0–8|躯干坐标中的世界向上方向、角速度除以 5、线速度|
|9–23|关节角相对活动范围中点的偏移除以半量程|
|24–38|关节角速度除以 73 rpm 对应的弧度每秒|
|39–53、54–68|同样按关节量程归一化的上一指令、本次参考目标|
|69–73|上一周期左脚、右脚、头颈、躯干、其他部件的平均法向力除以 35 N|
|74–76|躯干高度除以 0.2 m，已用回合比例，行走任务标志|

行走奖励前进与直立，惩罚横向漂移，倒下终止。起身奖励向站姿靠近、抬高躯干、双脚站稳。连续 50 个控制周期满足姿态误差约 5° 内、高度误差 12 mm 内、线速度小于 0.06 m/s、角速度小于 0.45 rad/s、双脚各承载超过 3 N、其他支撑低于 1 N 时，起身成功并给 60 分终奖。默认 12 秒超时截断。两项任务都惩罚关节止挡、颈部止挡峰值和持续时间、头颈触地、超速、扭矩与动作突变。info 的 costs 给出分项扣分。成功判据不代表避开了所有止挡或碰撞。

## 自测范围

`selftest.json` 记录 Gymnasium 三种配置检查、8 秒名义行走和 8 个起身入口的零残差回放。自测还要求随机环境在相同种子和动作下重放一致。名义行走躯干前进 0.406 m，8 个起身参考均站稳 1 秒。头颈冲击和止挡统计包括初始跌落，尖峰是 1 ms 仿真步的接触反力。每次强化学习步进不做完整 CAD 干涉检查，新策略仍需另行逐帧审查。

`ppo_smoke.txt` 仅验证 PPO 采样、更新和推理链路。这里没有交付收敛后的神经网络，也没有验证随机扰动成功率、冲击强度或实机安全性。
