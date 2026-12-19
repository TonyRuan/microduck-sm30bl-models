# MicroDuck SM30BL 整机强化学习仿真

本包把 42.3 cm 缩小版整机转换为 MuJoCo 刚体动力学模型，带可独立运行的 Gymnasium 环境和一份已经训练的 PPO 站立策略。身高 422.9 mm 对应机械零位；训练从双脚贴地、躯干后倾 14° 的站姿开始。可先看 [带横推的策略回放](results/balance.mp4) 和 [五项关节动作](results/joints.mp4)。

## 在本机运行

以下命令从解压后的包根目录执行。开发与复测用 Python 3.12 和 CPU。安装精细 CAD 检查所需的依赖会同时安装训练依赖。基础 MuJoCo 训练可只安装 `requirements.txt`。

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-cad.txt
```

macOS 用下面的命令在窗口中旋转整机、查看地面接触和手动调整关节。Linux 或 Windows 用 `python view_model.py`；Windows PowerShell 的虚拟环境激活命令为 `.\.venv\Scripts\Activate.ps1`。其他程序可以直接加载 `model/scene.xml`，通过名为 `stand` 的关键帧初始化姿态与伺服预载。[MuJoCo Python 查看器文档](https://mujoco.readthedocs.io/en/stable/python.html)

```bash
mjpython view_model.py
```

复测随包站立策略，以及启动一次新的前进训练：

```bash
python -m training.ppo evaluate --task balance --cad-guard --policy training/pretrained/balance.zip --episodes 3 --seed 91 --output runs/balance_eval
python -m training.ppo train --task track --cad-guard --steps 32768 --seed 7 --output runs/track
```

Python 接口按 Gymnasium 的五元组返回结果。环境每 20 ms 接受一个 15 维归一化动作，含义为相对站姿的关节目标角偏移。62 维观测包括关节反馈、上次伺服命令、躯干姿态信息、质心运动、足底载荷和任务指令。每步内部积分十次。奖励、观测的具体通道、动作顺序和恢复训练命令见 [训练说明](training/README.md)。[Gymnasium 环境接口](https://gymnasium.farama.org/api/env/) · [Stable-Baselines3 PPO](https://stable-baselines3.readthedocs.io/en/master/modules/ppo.html)

## 整机如何参与物理仿真

| 项目 | 模型里的实现 |
| --- | --- |
| 骨架与外形 | 自由浮动躯干及 15 个铰链。左右腿各五轴，加上颈、头和嘴的五轴。161 件 CAD 外观件逐个挂到所属刚体。世界坐标 X 向前、Y 向左、Z 向上。MJCF 使用米、千克、秒；角度状态使用弧度。 |
| 脚踝辅助轴 | 两脚均保留外侧舵盘、内侧轴承和共轴支承的结构与质量。两支点绕同一轴转动，在刚体模型中每个踝对应一个主动铰链。模拟器可输出两脚的地面反力。轴承内部载荷、间隙和叉臂挠度需另行测量。 |
| 质量与惯量 | 估算总质量 3.584 kg。计入 15 颗每颗 102 g 的舵机、每处 14 g 的五金与线束预算、背部 250 g 电池与电控载荷及按机械版实体 PETG 估算的打印件。质量、质心和惯量按各刚体分别配置。 |
| SM30BL | 默认型号为 SM30BL-C001 A/2、12 V。本包把额定 10 kgf·cm（0.981 N·m）作为每轴扭矩上限。位置伺服的增益、阻尼和 120°/s 命令变化率为仿真假设。实物的填充率、摩擦、回差、扭矩随速度变化和温升均有待标定。[飞特产品页](https://ftservo.github.io/ftservo-wiki/products/models/sm-30bl-c001/main/) · [厂家规格书](https://www.feetechrc.com/Data/feetechrc/upload/file/20260622/6391773557722774916658958.pdf) |
| 碰撞和传感器 | 物理引擎用简化形状及筛选后的碰撞配对求解足底、机身和机构接触。可选的 242 件 CAD 三角面检查涵盖支架、舵盘、插头和紧固件几何占位。IMU 安装在躯干。策略观测中的质心位置和速度、全局航向和两脚载荷来自模拟器，迁移到实物需要对应的测量或估计。 |

动力学入口为 [scene.xml](model/scene.xml)。可编辑的整机定义与参数包括 [robot.xml](model/robot.xml) 和 [逐关节、逐刚体参数](model/parameters.json)。已导出的运行文件可独立使用；重新从机械源设计导出几何，需把生成脚本放回完整工程的 `compact_small/simulation/` 目录运行。

## 仿真和训练实际测得的结果

| 检查 | 结果 |
| --- | --- |
| 基座、轴和惯量 | 23 项物理及 CAD 对照检查通过，包含 15 轴的方向与限位、所有外观件的位置、两脚支撑面和独立驱动响应。[物理验证记录](checks/physics_report.json) |
| 静站 | 开启位置伺服、基座自由，平地持续 8 秒。最后 2 秒左、右脚平均反力分别为 18.10 N、17.05 N；峰值关节扭矩 0.572 N·m。关闭驱动后的对照在 0.242 秒触发跌倒判据。 |
| 双足动作 | 连续 10 秒完成张嘴、转头、点头、歪头和屈膝。500 个采样姿态里，精细 CAD 检查有 1 帧报告左髋侧倾固定座擦到躯干，发生在 0.002 秒。该帧相对初始姿态的最大相对表面位移约 0.000022 mm，此数不是穿透深度。 |
| PPO 平衡策略 | 共训练 36,864 步，最后 4,096 步开启 CAD 检查。三个各 8 秒的独立随机推力测试中，策略完成 2 个；另一个在 2.84 秒触发左髋侧倾固定座与躯干相交。同样的三个种子下，保持默认站姿和均匀随机动作均完成 0 个。[回合明细](training/pretrained/evaluation.json) · [训练记录](training/pretrained/training_record.json) |
| 定向横推 | 随包 6 秒回放中，在躯干施加 4 N 横推 0.12 秒，最大姿态偏差为 1.36°，全程启用精细 CAD 检查。另有 5 秒的 6 N 横推、低摩擦、舵机扭矩降至 80% 的对照测试。[回放数据](results/balance.json) · [参数敏感性对照](results/robustness.json) |
| 前进任务 | 单独用 0.05 m/s 指令训练了 32,768 步。三个评估回合里双脚始终承重，速度跟踪均方根误差约 0.050 m/s。当前可训练前进控制，已验证的策略能力为双脚站立。本包没有经验证的步行策略或上机结果。[前进试验](training/benchmarks/track_smoke.json) |

做动作探索时建议启用 `--cad-guard`。它在每个控制周期的末端按实际关节角检查 CAD 表面，相交就报告零件名并结束回合。复算机械版原有的 400 个姿态，逐对零件的判定全部一致。仅用快速碰撞模型时，同一批姿态有 12 个漏报、3 个误报。另用新种子在两种任务的动作范围各抽 200 个目标姿态，站立范围出现 1 个快速模型漏报的右髋固定座接触。该检查离散采样，不能给出两次采样之间的扫掠碰撞、碰撞力或实际打印公差。[400 姿态回放](results/cad_guard.json) · [独立动作域抽样](results/action_clearance.json)

### 复现检查与回放

```bash
python checks/validate.py --cad-guard --out runs/physics.json
python -m cad_guard.verify
python -m training.check_contract --policy training/pretrained/balance.zip --output runs/contract.json
python examples/test_disturbances.py --cad-guard --policy training/pretrained/balance.zip --output runs/push.json
python -m pip install -r examples/requirements-video.txt
python examples/rollout_video.py --cad-guard --policy training/pretrained/balance.zip --output runs/balance.mp4 --seconds 6 --push 4
python examples/joint_demo.py --output runs/joints.mp4
```

## 来源和许可

机械版沿用并改造了 Pollen Robotics 的 MicroDuck 公开几何。此版本重做 SM30BL 安装、缩短机架、保留辅助轴并加入适配版的刚体惯量、碰撞几何和站姿。衍生三维模型按 CC BY-NC-SA 4.0 分享；上游软件与 MJCF 使用 Apache-2.0。[原始 MicroDuck 模型](https://github.com/pollen-robotics/microduck_rl/tree/5cb94acc14fdaeca0e0e2b20e076b18761db0aaf/src/mjlab_microduck/robot/microduck) · [三维模型许可](licenses/UPSTREAM_MODELS.md) · [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) · [上游软件许可](licenses/UPSTREAM_APACHE_2_0.txt)
