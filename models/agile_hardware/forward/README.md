# 冻结参考闭环对照

在项目根目录执行 `python -B agile_hardware/forward.py --crosscheck`。使用与 duck_torque/run/walk.py 相同的 Python 环境。场景来自 duck_torque/run/original.xml、agile_hardware/model/full.xml 和 pod.xml。每个场景由各自的 stand 姿态和预载启动，独立闭环，统一读取 duck_torque/run/reference.json 与 limits.json。策略每 20 ms 更新，力矩和角度每 1 ms 记录。无残差动作，无初速扰动。两套 15 轴结果逐项对照原 TorqueWalk.evaluate。11 轴只对控制器补齐缺失的四个头部通道，物理模型始终 11 轴，额外以 15 通道原策略逐帧复算投影。文件中的轴顺序跟随 MuJoCo actuator 顺序。

每个 JSON 包含整段、逐轴统计、有效摆动记录与哈希。NPZ 中 t、qpos、com、sole、clear、loads、slip、yaw、tilt、torso 为从零时刻起每 20 ms 记录的状态，ctrl 从首个命令起，torque、requested、angles、vel 记每毫秒值。min_sole_z_mm 是全段 CAD 足底最低点对地高度，受接触柔性影响可略小于零。min_forward_lift_mm 是所有合格前进步中，整块脚底离地峰值最低的一步。按项目 swing_events 规则，卸载 <1 N、离地 ≥1.5 mm、持续 ≥25 ms 且对侧 >3 N 的时间占比 ≥85%，再筛选前进 >1 mm。统计以 50 Hz 采样，前后摆动不完整的事件忽略。

触顶占比 any_leg_hit_pct 表示任意腿轴达到模型力矩限值的毫秒数占比。leg_pd_peak_Nm 是限幅前 PD 指令需求。轴峰值受仿真上限截断，无法推出真实热裕量。fell 表示倾角或重心高度达到跌倒阈值，提前终止须同时看 reason 与 detail。pod 的固定参考未走通，短试验的力矩不能与完整步态直接比较。改参诊断单独存放在 ../diagnostic/。
