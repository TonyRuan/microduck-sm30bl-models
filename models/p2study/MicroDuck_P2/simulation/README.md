# P2　仿真复验

Python 3.12。进入本目录后在独立环境内运行。生成结果保存在上级 checks 目录。重跑前可解压一份副本，避免覆盖存档。命令均只操作仿真。

```sh
python -m pip install -r requirements.txt
python verify.py balance --profile tuned --trace
python verify.py p1 --profile p1 --trace
python duck_env.py
python residual_test.py
python margin.py
python cadence.py
python series.py
python verify.py balance --profile run80 --seconds 60
```

- **balance.xml 配 tuned.json** 是 P2 默认版本。p1.xml 配 p1.json 复现上一版。模型与资产路径相对本目录。不要单独搬走 XML。查看器可用 stand 关键帧初始化。P2 也称 b10，tuned 参数来自 g90。归档前的中间试验记录中 balance 和 tuned 两个名字分别表示旧 P1 和旧 P1 步态。
- 默认自由基座、15 个位置执行器、1 ms 物理步长、50 Hz 控制，目标角每秒最多变化 120°。足底按点接触近似。步行时每个方向输出上限 0.980665 N·m。位置增益 12 N·m/rad、速度项 0.22 N·m·s/rad、等效电枢惯量 0.00032 kg·m² 都待实测。覆盖 15 轴的速度峰值含反驱。关节限位见 XML，[行走姿态框](bounds.json)比机械关节行程更窄。
- 终止原因 time 表示走到设定时长，仍要检查前进量、左右交替和侧漂。bound 指关节角越出工作区。运动轨迹 NPZ 内 qpos 为 50 Hz，torque、requested、vel、angles 和 contact 为 1 kHz。contact 的最后一维分别为法向力、按力加权的滑速和、法向力乘前向偏距之和、最大穿透及法向力乘侧向偏距之和。滑速按毫秒统计使用 ss 和 fs 字段。slip 字段仅是 50 Hz 快照。
- margin.py 仅改变全体舵机可用力矩。cadence.py 只变周期。series.py 重放 67 组测试，正 lag 是固定延迟，负 lag 为逐帧从 0 到其绝对值的整数毫秒均匀抽样。g 是加在躯干质心的克数，vy 是初始侧向速度。额外 320 ms 测试用 run80.json，默认环境不启用它。先用 [等预算复试表](../checks/等预算复试.csv)选一行，再按本目录的模型和 paired 中对应参数重放，例如下列两组。

```sh
python verify.py p1 --profile paired/trial_balance1
python verify.py balance --profile paired/trial_b101
```

## 强化学习使用范围

[duck_env.py](duck_env.py) 的 Duck 是有步态参考的 Gymnasium 环境。56 维观测含姿态、基座速度、周期相位、关节位置、速度和上次指令。15 维动作在 −1 至 1 之间，叠加到参考目标角的最大偏移为每轴 ±2°。场景使用仿真状态，奖励偏好约 0.08 m/s 的平地步行。未训练 PPO，也没有把它当作跑跳策略。环境不含实机驱动。

零动作运行 1000 帧与标称记录逐帧核对，qpos 最大差为 0。每帧每轴独立均匀动作的 [5 秒压力测试](../checks/residual.json)中，±0.05°、±0.25°、±1°、±2° 分别有 8、8、4、4 组在 8 个种子中完成。建议先用小幅残差和已测延迟做步态训练。实机迁移前应称量各总成，辨识位置阶跃、制动和空载转速，并标定足底摩擦、触地时间和通信延迟。宽角度起身或跑跳任务需要重新验证运动范围、碰撞和执行器模型。

## 几何及视频

[表面筛查](../checks/surface_checks.json)使用 CAD 三角面，排除同一舵机模组内的设计配合。340 与 320 ms 步态各取 1001 帧，行走角度框内另取 1200 个随机姿态及 800 个边界组合。240°/s 直驱起跳的保持与插值轨迹各按 4 ms 取 580 帧。未检出穿插。离散采样无法保证帧间、柔性线材或任意姿态无干涉。弹性机构未做几何检查。

视频的足部高度来自网格最低点，扭矩图展示已限幅输出的绝对值。视频复现另需 Pillow、imageio、imageio-ffmpeg 及可用的离屏渲染环境。

```sh
python video.py --scene balance.xml --trace ../checks/balance_tuned.npz --output ../walk.mp4
python video.py --scene balance.xml --trace ../checks/balance_tuned.npz --output ../feet.mp4 --slow
```

[脚跟冲击](../impact/README.md)　[双脚离地](../jump/README.md)　[被动回弹](../elastic/README.md)
