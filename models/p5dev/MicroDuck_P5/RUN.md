# P5 仿真与复验

**仅离线运行。** 所有策略都缺少真机传感器、舵机通讯和安全监控。整份目录可以独立解压使用，无需其他模型包。[返回结果](README.md)

## 快速核对

在解压目录内新建 Python 3.12 环境，以下命令按 macOS 或 Linux 编写。建议保留一份原包，在副本中运行。首先校验原始文件，生成新的报告后归档中的哈希值将不再适用。

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python verify.py
python fast.py
python replay.py
python evaluate.py prone ff --seconds 5.8 --plan matched --out replay
python policies/verify_back_stops.py
python policies/recheck_front.py --xml simulation/balance.xml --folder policies
```

可选步骤 `fast.py` 需要 C 编译器。它为当前 Python 环境的 MuJoCo 编译本地 tick.so，移动虚拟环境或更换版本时应删除并重新编译。没有此文件时使用较慢的 Python 实现。快速通道只用于本包的 15 轴模型。replay.py 重建初始条件及行走前段，每 20 ms 施加归档控制目标，逐毫秒积分，比较每个指令周期末的姿态。不同处理器或软件版本可能放大接触误差。它不重跑规划器。

## 重新运行试验

```sh
python suite.py front matched --out replay
python suite.py back matched --out replay
python suite.py moving matched --out replay
python chain.py --out replay
python generalize.py --out replay
python online_test.py --method online --out replay
python online_test.py --method calibrated --out replay
python online_test.py --method refine --out replay
python holdout.py --out replay
python samples.py --out replay
python edge_test.py --out replay
python release_load.py --out replay
```

- 前两行另可用 fixed 或 blind 替换 matched。fixed 保留姿态分类和侧翻控制，直接用已学的参考序列。blind 只对参数改变的 36 例用标称模型预测。matched 在预测中使用仿真的真实参数和完整状态，默认先试参考动作，扰动场景至多再搜索两轮，八个基准场景至多再搜索三轮。retry.py 读取 verified 下的失败记录，在 retry 中另存增加到四轮的结果。离线加算不等同于在地上重新挣扎几次。
- 组合测试使用 generalize.py 中的种子 50291。online 每 100 ms 根据标称模型跟踪参考。calibrated 用五个指令周期的反应估计延迟、输出系数、摩擦和电池质量，一次选定后续动作。refine 在前向或仰卧分支的第 5、30、44、55、67、76、85 个周期按实测仿真状态检查预测，必要时重选剩余轨迹，后段预测失败时保持站姿目标并中止搜索。各方法规划预算不同，不能只凭成绩归因于某一个因素。
- holdout.py 用种子 1973517 独立抽样，电池、摩擦、输出系数和初始角度为连续值。八类每类两次，每条使用 refine。samples.py 重算其中四段并保存完整轨迹。edge_test.py 使用失败样本训练后的附加分支。这个结果只作故障复测。release_load.py 只在归档出现预测器起身失败的 11 例中对照卸力。训练与评估都假设静止平地、给定接管时间和无噪声位置速度，预测消耗的墙上时间不推进仿真。
- 执行 `python train.py reflex` 和 `python train.py brace` 可用 CMA-ES 重新训练早期防倒与缓冲。用 `python field.py` 另测。侧向 47° 用 side_policy.py 的 SideBrace。它是软件预动作，模型上没有新增硬件。前向、仰卧、侧翻使用随包的已学动作参数。训练方法见[前向](policies/FRONT.md)、[仰卧](policies/BACK.md)、[侧翻](policies/SIDE.md)。原始搜索的全部中间代未收录。edge_train.py 和 edge_fit.py 分别搜索左侧预备动作和微调两轴，运行后写入 logs，不自动替换发布参数。
- 执行 `python summary.py` 从 verified 和 retry 的归档结果重建汇总及两张表。默认不混入 replay 中的新实验。

## CAD 与视频

```sh
python -m pip install -r geom/requirements.txt
python cad.py replay/*.npz
python -m pip install -r media/requirements.txt
python media/render.py adaptive
python media/render.py walk
python media/render.py recover
```

渲染默认读取 verified，需相应轨迹及同名的 _cad.json、中文字体和可用的 OpenGL。CAD 检查按不同连杆的三角网格进行，包含随包五金及预计算角区间。检查为离散采样，不能覆盖线束、公差、变形和连续扫掠的所有干涉。MuJoCo 使用简化碰撞几何，CAD 另行检查，未将穿透后的帧改写为无碰撞姿态。地面最低点包含接触模型的软压入量。

## 数据字典

- NPZ 中 q0 为初始广义位置。qpos 是每步积分后的广义位置，vel 为步前速度。ctrl 是每 20 ms 下发的目标角。torque 是每轴实际仿真驱动力矩，stop 是关节限位约束力矩绝对值。touch 依次为左脚、右脚、头颈、躯干及其余连杆的法向接触力。com 取子树质心。phase、ok 按控制周期记录。单位为 m、s、rad、N、N·m。
- JSON 中 fall 统计接管前，rise 统计接管后至步态开始前。settle 是接管后最后一次不达标结束的相对时间，另需留出末秒确认。walk_m 是包括步态衔接期的质心水平位移。rise.neck_ms 只计颈根俯仰轴触及动态力矩上限的累计毫秒数。峰值接触力用 5 ms 移动平均，止挡力矩为瞬时峰值。
- 同一条轨迹的 CAD 结果含输入 SHA-256 和相交部件及帧号。trials.csv 含对照、扩展搜索和训练后复测，批次之间重复使用了场景，不能加总为独立成功率。
