# P3 训练环境与验证方法

**默认入口是 balance.xml 和 tuned.json。** 机身自由，站立初姿在 stand 关键帧中。15 个位置执行器，控制频率 50 Hz，物理步长 1 ms，目标角每秒最多变化 120°。P3 的足部沿用 P2 低脚，assets/P2 含必需资产，assets/P3 是补强小腿。不要移动或单独复制 XML。

## 重放与训练

在本目录副本中用 Python 3.12 启动。结果写入上一级 checks，带 --trace 会覆盖同名轨迹。若要保留发布哈希，请在副本里重跑。脚本均为仿真用途。

```sh
python -m pip install -r requirements.txt
python verify.py balance --profile tuned --trace
python duck_env.py
python residual_test.py
python verify.py balance --profile straight --seconds 60
python verify.py balance --profile sprint --seconds 60
python series.py tuned
python series.py straight
python bench.py balance tuned 20
```

[duck_env.py](duck_env.py) 提供 Gymnasium 的 Duck 环境。56 维观测包括躯干朝向、浮动基座速度、参考相位、实际角度、角速度及上一条指令。15 维动作依次是左腿五轴、颈俯仰、头部俯仰偏航横滚、喙和右腿五轴。动作归一化到 ±1，对应步态参考角上最多 ±2° 的修正。奖励偏好平地 0.08 m/s 行走，惩罚倾倒、偏航、过大出力和动作。参考控制使用仿真质心与姿态，实机需要对应的状态估计。

[环境自检](duck_env.py)先运行 Gymnasium 的接口检查，再用 1000 个零残差动作核对轨迹。关节和基座位置向量 qpos 的最大差为 0。观测空间声明无穷上下界会产生提示。对各轴每帧独立均匀扰动 [5 秒](../checks/residual.json)，最大偏移为 0.05°、0.25°、1°、2° 时，8 个种子中分别完成 8、8、4、5 个。训练初期宜用小幅动作。

```sh
python -m pip install -r requirements-ppo.txt
python ppo_test.py
```

[PPO 短训练](ppo_test.py)在 CPU 上从头采集 8192 帧，进行 16 轮采样，每轮 4 个优化周期。Fine 包装器把动作幅度压到 ±0.20°。保存、重载后实际评估 1000 帧。结果见[记录](../checks/ppo.json)和[测试权重](p3_smoke.zip)。参考步态独立走 1.6130 m，叠加已训练小修正后走 1.6125 m，限幅占比由 0.155% 变为 0.180%。这项试验只验证训练和模型读写流程，尚未得到有实用收益的独立行走策略。复现的浮点结果可能因设备而异。

## 复验口径

- [模型质量](../checks/mass.json)逐件汇总，打印件质量来自单件切片。惯量根据部件几何及质量合成，未从每条挤出线重建。手册的舵机标定表按自身正方向填写。测量要包含舵机、盘、线、紧固件和实际后托载荷，避免重复计重。
- [姿态边界](bounds.json)为受测工作区，比 XML 中部分关节的机械范围更窄。bound 表示越出工作区，和达到力矩上限分开处理。time 仅表示未提前停止。应另看前移、侧移、交替次数和滑速。足底以接触球近似，轨迹净空另由可视脚掌网格最低点计算。碰撞代理主要处理地面，各刚体间未开启全量自碰撞。独立 CAD 筛查见[默认与跳跃](../checks/surface_checks.json)及[另外两套步态](../checks/extra_surfaces.json)。排除了同一轴内部设计配合，采样无法覆盖任意动作或帧间碰撞。
- 步行按绝对额定力矩 0.980665 N·m 恒定封顶。位置刚度 12 N·m/rad、速度阻尼 0.22 N·m·s/rad、等效电枢惯量 0.00032 kg·m² 是建模假设。起跳测试另加简化转速约束。均未完成回差、温升、总线响应和电源压降实测。
- 轨迹 qpos 以 50 Hz 保存。torque、requested、vel、angles、contact 以 1 kHz 保存。sat 为任一轴在一毫秒内触及上限的时间占比，双轴同时触限只计一次。ss 取单脚负载高于 3 N 的接触样本，fs 按法向冲量加权，单位 mm/s。slip 是 50 Hz 快照，容易有相位偏差。
- 正值 lag 为固定附加延迟，负值表示从 0 到绝对值逐控制帧均匀抽样整数毫秒。附加质量 g 放在躯干质心处。bench 的 quant 场景用 4096 格/转量化位置指令，保持角速率上限。light 与 link 分别改变整机或膝踝刚体的质量及惯量。该组独立敏感性测试不能代替实测辨识。
- 可用 p1.xml 配 p1.json、p2.xml 配 p2.json 复验对照版。quick 和 jump 两个目录有独立的复验脚本。不要把规划的跳跃轨迹直接发到舵机。

## 称重后校正场景

将[称重表](../guide/实称记录.csv)中已称部分填进 JSON。键取第一列，值取该种零件的**合计克数**，例如 15 颗舵机的去盘净重总和。可只填已称项。下面的数值仅用于演示。

```json
{"cargo": 248, "left_shin": 31.2, "right_shin": 31.1}
```

```sh
python rebuild.py measured.json calibrated.xml
python verify.py calibrated --profile tuned --trace
```

[校正脚本](rebuild.py)会按质量比例重算每个刚体的质心、全惯量和静立预载，拒绝覆盖已有模型。假设每个零件的局部质量分布、安装位置和几何不变。后托电池的重心若已移动，需另改安装坐标。默认训练入口始终引用 balance.xml。
