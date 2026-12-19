# P1 步行控制复验

当前推荐 heading17.json 配合 heading.py 的 TrimPolicy。外层每 20 ms 更新一次位置目标，周期 340 ms，pitch_trim 设为 12.7 度。机构、驱动增益、限幅、物理步长和训练保护角沿用 P1。直行时将机身偏航做一阶低通，每帧取 6% 新样本。把该估计的四分之一作为双膝位置差动的修正量，每侧最多 0.95°，两腿的膝轴方向相反。实物需要能给出相对起始朝向的估计。该策略只在仿真中验证，不能用作未经标定的实机指令。

P1 实测输入文件为上层 MicroDuck_SM30BL_P1/simulation/balance.xml，SHA-256 c9b777bbda21c6a490de319b93b57cd3879c95d5d15f7e9c818834754e1756fe。按该输出的原始角限 bounds.json 复验。heading_results.json 为此方案十五项单次试验，含未通过的工况。标称轨迹在 headingcheck/balance_heading17_1.0_0.npz。stable.json 和 stable_check 目录保留无膝差动反馈的基线。check/ 为更早的 Balance15 模型，不能作为 P1 的证据。

在本目录用项目 MuJoCo 4.1.0 环境复查，OUT 指输出的独立目录。

```sh
export MODEL=../MicroDuck_SM30BL_P1/simulation/balance.xml
OUT=retest python -B probe_heading.py heading17
OUT=retest python -B long.py
```

lag 为非负时表示每帧在该毫秒数后切换到新目标。负值 -5 或 -10 表示每帧在 0 到 5 或 10 ms 的整数区间内均匀取样，NumPy 随机种子为 8765 加上区间上限。它描述的是所有轴共用的时延，没有逐轴通信错峰或丢包。ratio 表示力矩限幅的倍率，g 表示额外质量克数，vy 表示初始横向速度。腰梁和头部等实际制造差异需要重新核对。

20 秒名义、固定和变化的延迟、减至 85% 出力、90% 与额外 5 ms 等 14 项均完成，左右交替均 107 次。仅 75% 出力在 6.18 秒触及右踝行走角限。测试组合不代表概率，RMS 不代表全时刻都有余量，名义上任一轴触顶时间占 4.665%。

额外 60 秒复验见 headingcheck/long.json。标称、固定延迟 5 ms、固定延迟 10 ms、85% 力矩上限、90% 力矩加 5 ms 这五项均走满 60 秒，各交替 343 次。标称前进约 5.096 米，侧偏约 77 mm，最大关节 RMS 约 0.395 N·m。0–10 ms 逐帧随机延迟在 25.40 秒触及左踝角限。
