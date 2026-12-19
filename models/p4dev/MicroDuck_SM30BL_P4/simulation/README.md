# P4 行走与恢复训练

所有代码仅操作仿真。主机 `balance.xml` 与带可拆护杠的 `trainer.xml` 均含自由基座和 15 个位置执行器。头颈、双腿、下喙保持独立。1 kHz 积分，50 Hz 发送控制目标。基座坐标用米和 wxyz 四元数，其余角用弧度。按轴次序先左腿五轴，再颈俯仰、头俯仰、偏航、滚转、喙，最后右腿五轴。各腿顺序为髋偏航、髋滚转、髋俯仰、膝、踝。正向以 XML 为准。

## 复现

建议在单独的 Python 3.12 环境中从 simulation 目录运行。数值对照用 MuJoCo 4.1.0。新输出在上级 replay 目录，保留交付记录。

```sh
python -m pip install -r requirements.txt
python demo.py --full --jobs 3
python chain.py ff
python chain.py fb
python ablate.py ../replay/ablation.json
python smoke.py
cd ../recovery
python validate_recovery.py --matrix --jobs 3 --out ../replay/recovery
```

- [主机控制参数](balance.gait.json)和[带护杠参数](trainer.gait.json)分别使用 CMA-ES 搜索、候选筛选和时序复核。优化项含躯干角、髋膝角、颈头姿态、周期、抬腿和反馈增益。步长、质量、力矩上限和接触保持物理模型给定值。旧的 tuned.json 用于对照和初始化。限制姿态相对于目标展开，不对基座施加外力。
- [步行对照](../results/walk_tests.json)从 XML 站立关键帧起步。先用 1 秒渐变进入新站姿，保持 0.6 秒，再交给闭环。在控制周期之间保持命令。测试改变电池质量时同形状重算惯量和步态静态前馈，预备关键帧不变。命令延迟按每帧 0 至给定毫秒间均匀取整数。20 秒原参数对照的身体与质量仍用 P4。
- [主机步态记录](../results/walk.json)中的着步要求摆动脚卸载至 1 N 以下持续至少 25 ms，完整脚底在该段最高离地至少 1.5 mm，至少 85% 采样由另一脚承重超过 3 N，且摆动前移超过 1 mm。左右交替数取相邻合格事件换脚的次数。判定通过还要求走完全程、交替次数大于 3.3 × 运动秒数、前移大于 0.045 ×（运动秒数减 0.9）米、末端横偏小于 14 cm、步态角未超 [bounds](bounds.json)、控制采样时非足单点接地力低于 1 N。踝连杆接地计入对应脚，向前距离按世界 X 轴质心位移。步态范围含喙闭合侧 −0.15° 容差，XML 关节本身从 0° 起算。
- [前倒接续](../results/chain.json)和[后倒接续](../results/chain_fb.json)先运行恢复 9 秒，只有进入保持至少一秒后才切换步态。两段前 9000 个姿态与对应独立记录完全一致。前行距离按步行起点的朝向投影。接续试验只跑 17 秒，不支持训练护杠版持续直走的结论。
- [颈部对照](../results/ablation.json)比较相同控制器装拆护杠，并筛选理想扭簧。无护杠 4 个初态均未恢复，属于该控制器在这些条件的对照。助力的完整扰动复验见 [experiment](../experiment/README.md)。
- 重放影像需要另装 [媒体依赖](../media/requirements.txt)。从包根执行 `python media/render.py chain`，也支持 walk 和 recover。渲染每秒 25 帧，取自原始状态。未插入姿态过渡。

## 力矩口径与接触

按 [SM-30BL-C001 规格](https://ftservo.github.io/ftservo-wiki/products/models/sm-30bl-c001/main/) 12 V、额定 10 kgf·cm 取 0.980665 N·m。30 kgf·cm 只用于构造线性转速曲线的零速截距。按 [A/2 资料](https://www.feetechrc.com/Data/feetechrc/upload/file/20260622/6391773557722774916658958.pdf) 的空载转速基准 73 rpm，正向加速时将上限取额定值与线性转速曲线较小者，制动仍允许额定值。此为估算模型。降额试验按比例收紧额定上限，未模拟电压与转速联动。**加载裸 XML 仅有静态限幅**，每毫秒按速度修正由 drive.py 和恢复程序执行。

P99 先对单轴每毫秒限幅前请求的绝对值取分位，再取最重一轴。峰值为所有轴、所有时刻的最大请求。RMS 取实际输出。步行限幅占比是至少一个执行器的请求被截断的毫秒占比。恢复限幅时间按达到动态上限计算。视频面板仅计达到固定额定值的时间，速度衰减另见数据。平地接触使用足底接触和外形凸包，机内碰撞采用简化代理。新托、电池和护弧不靠代理认定机内无干涉，轨迹另查真实网格。

## Gymnasium 与 PPO

```sh
python -m pip install -r requirements-training.txt
python duck_env.py
python smoke.py --reload
python ppo.py recover --steps 12288
python ppo.py walk --steps 8192
```

`from duck_env import DuckEnv` 后可创建 `DuckEnv('walk')` 或 `DuckEnv('recover')`。环境观测 73 维，含机体坐标的竖直方向、角速度、关节角速与目标、上次动作、相位、时间、支撑和任务标识。动作 15 维，范围 −1 至 1，叠加于反馈控制器，步行每轴至多 ±0.4°，恢复 ±1.5°。恢复命令变化率限制每周期 6.1°。奖励含姿态、速度或双脚站稳、输出、越限和动作变化惩罚。大幅侧翻会提前终止。环境使用仿真真值和确定的开局工况，尚无硬件观测器或自主跌倒识别。

随机化包含 200、230、235、240、300 g 电池，摩擦 0.55–0.90，输出系数 0.88–1.0，周期内随机命令延迟最高 5 ms，恢复时初始俯仰 ±2°、侧倾 ±1°。未覆盖实际回差、堵转热保护、总线丢包、结构变形和电池压降。单次短训后以相同种子比较参考控制与策略。见 [步行复测](../results/learn/walk_ppo.json)、[起身复测](../results/learn/recover_ppo.json)、[权重重载及零动作一致性](../results/learn/zero_action.txt)。两份权重为仿真训练起点。未观察到全面优于参考控制器的结果，交付演示均用参考控制。训练权重没有通过实体复核，不能直接下发到实机。

## 按实物回填质量

[主机质量账本](balance.mass.json)和[训练版](trainer.mass.json)记录各件质心、质量和单位质量惯量。均匀体近似结合实际切片估算重量。将实测克数写入 JSON，如 `{"battery":250,"electronics":98,"pads_straps":12}`，保存为 weights.json。执行 `python rebuild.py weights.json measured.xml` 生成主机新文件。相同 key 表示一组同名件的总质量，按原比例分配。此命令仅调整质量，改变形状、插头位置或电池安装位置需要重建几何、质心及惯量。重新评估前不要覆盖参考 XML 和记录。
