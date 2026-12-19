# P6C 强化学习仿真环境

从 `P6C/rl` 启动。环境只使用本包上一级目录中的 recovery.py、base.py、brace.py、brake.py、相应的参数文件、data 和 P6 子目录。没有实机接口。

```bash
python -m pip install -r ../P6/simulation/requirements.txt
python selftest.py --checks-only --out interface.json
python selftest.py --jobs 2 --out selftest.json
```

第一项检查运行 Gymnasium 的三种配置和随机参数固定种子复现。第二项检查还会用当前动作库对八个入口和 8 秒行走进行零残差回放。切换动作库后需重新启动进程并运行第二项检查。检查脚本只在显式传入 `--out` 时写入报告。

## 被动承力面

模型固定使用 P6B 的 seat。每个物理步由 `P6/probe/seat.py` 的 apparatus 与 support 机制替代颈部及左右髋俯仰的三处原数值止挡，载荷只在压缩时产生。默认接触角为颈部 −55.025°、左髋 −54.025°、右髋 +54.025°，角刚度 355 N·m/rad，阻尼 0.43 N·m·s/rad。加载裸 XML 无法复现该机制。传入 `seat=False` 会报错。

若颈部低于 −56.948°、左髋低于 −54.578° 或右髋高于 +54.578°，环境在本次 20 ms 周期结束时终止回合，额外扣除 25 分并设置 `info["secondary_contact"]`。这是二次接触角度筛查，未逐步执行完整 STL 碰撞检测。止挡反力包含被动承力面，单毫秒接触峰值仅为刚体仿真估计。

## 可选 PPO 接入

```bash
python -m pip install stable-baselines3==2.9.2
python train.py --task getup --steps 256 --randomize
python train.py --task walk --steps 65536 --save walk_trial
```

训练总步数向上取整至 256 的整数倍。第一项测试只检查采样、一次更新与推理。第二项展示如何持续训练和保存权重。参数 `--direct` 关闭动作库参考。零残差回放成功仅表示参考控制器在对应模型中可运行，不能据此判断 PPO 已收敛。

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

行走奖励前进与直立，惩罚横向漂移，倒下终止。起身奖励向站姿靠近、抬高躯干、双脚站稳。连续 50 个控制周期满足姿态误差约 5° 内、高度误差 12 mm 内、线速度小于 0.06 m/s、角速度小于 0.45 rad/s、双脚各承载超过 3 N、其他支撑低于 1 N 时，起身成功并给 60 分终奖。默认 18.5 秒超时截断。两项任务都惩罚关节止挡、颈部止挡峰值和持续时间、头颈触地、超速、扭矩与动作突变。info 的 costs 给出分项扣分。成功判据不代表避开了所有止挡或碰撞。

## 证据边界

`interface.json` 仅记录 API 检查，其 nominal 数组为空。`ppo_smoke.txt` 是 256 步 PPO 接入日志。名义回放得分仅用于训练诊断，回合会在达成站稳条件时结束，整段固定时长的正式评估请按 P6C 顶层流程重跑。策略修改后应另做 CAD 校验与参数扰动复测。尚未验证实机安全性。
