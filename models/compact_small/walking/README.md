# MicroDuck SM30BL 步行仿真与模型验收

42.3 cm 缩小版，15 颗 SM30BL-C001 A/2，双踝带同轴辅助支撑。本版修订躯干髋部让位、足底接触和步行训练环境。整机为 3.583 kg 的自由基座刚体模型，平地、重力和额定扭矩约束均已开启。模型可以用来研究交替步态、比较策略、发现自碰撞和做参数敏感性试验。实物的舵机持续输出、装配间隙、脚底摩擦和打印件刚度仍待标定。

[20 秒 PPO 行走录像](results/ppo_walk.mp4) · [同一回合的脚步慢放](results/footwork.mp4) · [参考控制器完整录像](results/reference_walk.mp4)

## 两只脚之前为什么没有迈开

旧前进任务的 32,768 步训练学会了留在原位。三个评估回合中，两脚一直承重，支撑状态切换 0 次。旧奖励考核速度、位置、姿态与高度，同时扣除动作变化、力矩和滑动；它没有分别约束摆动脚、承重脚和落脚顺序。对 0.05 m/s 这样的小指令，保持站姿可以持续得分，同时避免过早摔倒或碰撞。原试验能说明那次训练停在双脚支撑，无法单凭它断定机器的腿迈不开。

本版先用自由基座动力学搜索一个能左右换脚的闭环参考步态。在同一机械结构上，两腿相位错开半个周期，控制器按躯干姿态、角速度和前进速度调整关节目标。PPO 再学习每轴至多 ±2° 的修正，奖励考核整脚离地、另一脚承重、向前落脚、滑动和姿态。基座与脚的世界位置均由物理积分产生，可从独立重置回放每一个实际下发的关节命令。[参考控制器](learning/README.md) · [训练环境和动作定义](control/rl/README.md)

## 在模型里找到并修正的问题

| 问题 | 证据与修订 |
| --- | --- |
| 左髋固定座与躯干相交 | 复现了旧策略种子 93 在 2.840 s 的失败，当时左髋偏航仅 +0.0000716°。固定座随偏航关节活动，所以整段偏航行程都要检查。躯干两侧按固定座的扫掠体局部让位，去掉约 1.08 g 材料，并更新质心、惯量、显示网格和精细碰撞网格。按刚体 CAD 计算，全行程左、右间隙下界分别为 1.216 和 1.212 mm。原来的三个推力回合在单独换上新躯干后均站满 8 秒。[截面图、打印 STL 与复测](hip/README.md) |
| 脚掌接触地面的形状与刚度 | 原来每脚使用 12 个圆球接触点。行走时直接测整块可见脚掌 CAD 的最低点，发现旧接触在着地冲击下过软，在边缘也低估了支撑轮廓。现在每脚用 48 个接触点，取自实体脚掌底面，水平轮廓近似误差低于 0.10 mm。地面摩擦沿用原值，物理步长从 2 ms 减到 1 ms，接触时间常数收紧到 2 ms。脚底打印件的形状与尺寸沿用机械版。 |
| 地面嵌入量 | 用同一参考策略、同为 12 s 的试验，整脚嵌入地面的最大值从 2.022 mm 降至 0.466 mm。承重采样中位数从 0.495 mm 降至 0.012 mm。新模型物理步长再减半时，12 s 前进距离从 1.019 m 变为 1.038 m，最大嵌入降至 0.371 mm。20 s PPO 回合的最大嵌入为 0.557 mm。软接触仍有可量化的误差。[两代接触与步长对照](sole/comparison.json) · [MuJoCo 接触求解器](https://mujoco.readthedocs.io/en/stable/modeling.html#solver-parameters) |
| 扭矩与落地冲击 | 每个舵机按 A/2、12 V、0.981 N·m 额定值限幅。原参考步态 8 s 内，左膝有 37.75% 的时间处在额定上限。加入基于空载速度、堵转与额定值的电机驱动近似后仍能行走；仅把各轴可用力矩收紧 5%，原参考策略在 4.786 s 达到跌倒判据，收紧 10% 后为 3.759 s。实物连续承载、温升、制动能力和供电压降会影响这个余量。[15 轴功率、饱和度与衰减试验](actuation/README.md) · [厂家规格](https://ftservo.github.io/ftservo-wiki/products/models/sm-30bl-c001/main/) |

## 看懂步行证据

PPO 使用 80 维观测与 15 维动作，在修订后的模型上实际完成 8,192 个环境步、640 次梯度更新。基础参考控制来自参数搜索。附带的策略演示有参考步态辅助的强化学习，不代表从零动作冷启动也学会了这套步态。[训练记录](control/rl/pretrained/training.json) · [PPO 权重](control/rl/pretrained/policy.zip)

| 从静止起步，平地 20 秒 | 闭环参考控制 | 参考控制 + PPO |
| --- | ---: | ---: |
| 全身质心前进 | 1.764 m | 1.708 m |
| 横向累计偏移 | −0.061 m | +0.129 m |
| 左 / 右完成的摆脚和落脚 | 59 / 60 | 59 / 60 |
| 先后落脚的异侧切换 | 118 / 118 | 118 / 118 |
| 左 / 右整脚净空中位数 | 13.5 / 13.9 mm | 13.3 / 14.7 mm |
| 承重接触点平均切向滑速 | 5.8 mm/s | 6.0 mm/s |
| 每 1 ms 精查整机 CAD 时有相交的姿态（含初态） | 0 / 20,001 | 0 / 20,001 |

录像的脚步计数按 1 ms 原始数据验收。一次摆脚需连续至少 25 ms 低于 1 N 载荷，整块 CAD 脚底最大净空至少 1.5 mm，对侧脚至少 85% 的时间承重超过 3 N。另核对摆动脚在世界坐标中确实前移。PPO 回合左右脚每次摆动平均前移 29.3 和 32.2 mm，身体其他部位的地面支承力始终为零。地面彩点是实际落脚位置的可视化标记。右侧图表显示整只脚底最低点和两脚地面法向力；显示高度下限为零，原始数据保留嵌入量。[PPO 逐步验收](results/ppo.json) · [参考步态逐步验收](results/walk.json)

三个未用于训练的初始扰动种子都完成了 20 秒 PPO 步行，并开启每个控制周期的整机 CAD 检查。与同种子的闭环参考相比，本次 PPO 平均回报较低。标称 0.05 m/s 指令下，PPO 录像的平均速度是 0.085 m/s，且有横向偏移。这个结果支持将模型作为训练和对照平台；速度跟踪、转向和跨条件泛化需要分别验证。[四种控制对照](control/rl/pretrained/evaluation.json) · [带 CAD 的独立种子评估](control/rl/pretrained/cad_heldout/evaluation.json)

原参考步态在 12 秒的七种平地测试中完成六种，包括初速扰动和两侧 2 N 短推。把滑动摩擦系数从 0.75 降至 0.50 后，9.82 秒时失稳，跌倒附近出现另一组髋俯仰硬件与相邻支架的 CAD 干涉。新的躯干让位修复的是两侧固定座与躯干的间隙。其他关节组合继续接受完整 CAD 检查。[逐场景结果](results/teacher_robustness.json)

针对扭矩余量和地面摩擦，再以多个工况共同搜索了一套备用反馈参数。在 12 秒实测仿真中，舵机额定能力设为 100%、95%、90% 时分别走了 1.21、1.23、1.19 m，均通过交替步态判据。单独降到摩擦系数 0.50 也通过。把 90% 出力和 0.50 摩擦同时施加时，模型保持直立并前进 1.03 m，但只有 46/55 次相邻落脚属于异侧，未通过严格的交替验收。五组共 3,000 次控制点 CAD 检查均无零件相交。这套参数用于复测出力余量；上面视频和 PPO 模型使用表中的原参考控制。[降额版参数](learning/derating_parameters.json) · [五工况复测](results/derating_checks.json) · [复算脚本](learning/domain_check.py)

## 本地运行和继续训练

解压后进入包含本 README 的目录。验证环境为 Python 3.12、CPU 版 MuJoCo。安装 `requirements-cad.txt` 会一起装好训练框架与精细 CAD 检查依赖；仅做快速训练可安装 `requirements.txt`。

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-cad.txt
python -m control.rl.ppo evaluate --policy control/rl/pretrained/policy.zip --cad-guard --seconds 20 --episodes 3 --seed 81 --out runs/eval
python -m control.rl.ppo train --steps 8192 --seed 7 --out runs/train
```

可直接载入 [MJCF 场景](model/scene.xml)，从 `stand` 关键帧重置。Windows PowerShell 用 `.\.venv\Scripts\Activate.ps1` 激活虚拟环境。复现视频中的逐毫秒物理解算、整机 CAD 检查和画面：

```bash
python verify_walk.py --commands results/ppo_commands.npz --cad-every 1 --output runs/ppo
python -m pip install -r requirements-video.txt
python render_walk.py --trace runs/ppo.npz --policy ppo --output runs/ppo_walk.mp4
python render_walk.py --trace runs/ppo.npz --policy ppo --slow --output runs/footwork.mp4
python sole/check_contact.py --out runs/contact_comparison.json
```

快速迭代时可省略精细网格检查，或用 `--cad-every 20` 在 50 Hz 控制点取样。它检测刚性 CAD 表面在被采样时刻的交叠；打印变形、线束轨迹、紧固件受力和两个物理步之间的连续扫掠仍需单独检验。质心位置、世界航向、地面反力及整脚净空直接取自仿真；移植控制器前要通过传感器或状态估计实现这些观测。

机械外形源自 Pollen Robotics 的公开 MicroDuck 模型，经过 SM30BL 适配、机架与躯干修订。衍生模型按 CC BY-NC-SA 4.0 分享，上游软件及 MJCF 按 Apache-2.0。[MicroDuck 上游](https://github.com/pollen-robotics/microduck_rl) · [模型许可](licenses/UPSTREAM_MODELS.md) · [软件许可](licenses/UPSTREAM_APACHE_2_0.txt)
