# 左右脚交替的参考控制器

从整机的 `stand` 关键帧起步。`policy.py` 读取 26 个参数，并根据步态相位，分别给左右腿生成相差半圈的目标，再用机身俯仰、侧倾、朝向、角速度和前向速度做反馈修正。头颈与嘴保留参考姿态。每 20 ms 更新一次控制目标，在 MuJoCo 里积分 20 个 1 ms 物理步，扭矩受 12 V A/2 的额定值限制。关节目标也受各自的机械行程和 120°/s 的命令变化率限制。控制器使用仿真机身姿态和前向速度，实物需要 IMU 与速度估计。

该参考控制器用 CMA-ES 对受限位置伺服的闭环参数进行搜索。每个候选都从自由基座站姿独立积分，在真实受力、实际脚底离地、摆脚前移、接触滑移、方向和连续行走时长上评分。模型不指定基座轨迹或强制脚的位置；基座和足底运动来自重力、地面接触与电机扭矩。此参考可以独立执行，也可用于强化学习的残差动作。

从整个仿真包的根目录运行：

```bash
python learning/run.py --seconds 20 --out runs/walking_commands.npz
python verify_walk.py --commands runs/walking_commands.npz --cad-every 20 --output runs/walking_check
python learning/robustness.py --seconds 12 --cad --out runs/walking_variations.json
```

第一条命令输出真实施加的 50 Hz 目标、自由基座状态和质心轨迹。第二条从独立的重置状态重放命令，检查整块脚底网格是否离地、另一脚是否承重、步幅、转向、力矩、滑移与 CAD 相交。第三条每回合重新运行反馈控制器，分别改变起始水平速度、地面摩擦或施加作用于躯干质心的短脉冲。每个场景的通过条件和原始数值均会存入 JSON。

## 可选的参数再搜索

复现已有控制器只需 Python 与 MuJoCo。重新优化参数还需要 `cma`、NumPy 和 C++17 编译器；本机带加速器的搜索支持 macOS 和 Linux。下面从随附的参数继续优化，并把结果写入新文件。

```bash
python -m pip install -r learning/requirements-search.txt
python learning/optimize.py --start learning/parameters.json --low-slip --seconds 7.2 --sigma .13 --workers 4 --pop 16 --gens 50 --out runs/search.json
python learning/run.py --params runs/search.json --seconds 20 --out runs/new_commands.npz
```

`oscillator.cc` 用同样反馈律并行评估候选。第一次搜索会调用 `build_optimizer.py` 编译本机加速器。长时复验使用纯 Python 的 `WavePolicy`，可在 MuJoCo 的常规 Python 环境独立运行。优化指标中的离地事件使用控制频率采样，独立验收按每一个物理步检查承重、离地、落脚和机身姿态。

## 输出扭矩下降时使用的另一套参考参数

`derating_parameters.json` 是单独优化的参考控制器。参数搜索让每个候选分别在 90%、95%、100% 输出力矩和额定输出搭配低摩擦地面下实际行走，评分优先保留最弱舵机条件下的成功动作。电机以轴的实际速度计算每个 1 ms 物理步的驱动方向扭矩上限，制动方向仍受相同额定扭矩上限约束。该速度关系为规格推导的敏感性模型。

```bash
python learning/run.py --params learning/derating_parameters.json --seconds 12 --out runs/alternative.npz
python learning/domain_check.py --params learning/derating_parameters.json --seconds 12 --cad --out runs/derating.json
python learning/optimize.py --multi-domain --start learning/derating_parameters.json --seconds 4.6 --sigma .13 --pop 16 --gens 25 --out runs/multi_domain_search.json
```

五个较长工况采用纯 Python 闭环轨迹回放，每个采样时刻检查整机 CAD。验收同时检查整块脚掌离地、左右交替、摆动前移、前进距离与方向。各工况的原始速度、力矩比例、步数、方向与 CAD 记录见 [降额工况实测](../results/derating_checks.json)。
