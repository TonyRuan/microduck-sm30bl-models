# 复跑和结果索引

压缩包解压后进入 `platform_compare`。两个模型均带有场景 XML、独立网格目录、关节顺序和站姿关键帧 `stand`。不必重建原有工程。建议在副本中复跑，脚本默认写入本目录的同名结果。

## 运行

本次使用 Python 3.12、MuJoCo 4.1.0 和 CPU。裸仿真只需 NumPy、MuJoCo，进一步训练和复核请按清单安装。Mac 或 Linux 环境可用下列命令。

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-cad.txt -r requirements-video.txt
python smoke.py
python bench.py --cases stand walk turn --jobs 2 --out local_run
```

[bench.py](bench.py) 默认共 75 种工况 × 2 台，每组从站立重开。重跑全部报告可使用下列命令。每段回放从静止起步，不给机身附加支撑。CAD 模型需要 python-fcl，视频编码使用 imageio-ffmpeg。中文字体支持 macOS 的冬青黑体或华文黑体、Linux 的 Noto Sans CJK 等，详见 [render.py](render.py)。

```sh
python bench.py --jobs 4
python validate_walk.py
python geometry.py biped --stride 5
python geometry.py quad --stride 1
python biped/tray_scan.py
python biped/audit.py
python quad/check_ranges.py
python highstep.py
python generalization.py
python render.py --task walk
python render.py --task turn
```

两台各三次训练和结果导出如下。若只要运行现成策略，使用 `python smoke.py --policies` 即可。

```sh
for robot in biped quad
do
    for seed in 7 31 86
    do
        python rl.py "$robot" --seed "$seed" --steps 8192
    done
done
python summarize.py
```

代码入口也可直接接入 Python。

```python
from rl import LeggedEnv
from stable_baselines3 import PPO

env = LeggedEnv("quad", seconds=20, randomize=False)
model = PPO.load("runs/quad/ppo_7.zip", device="cpu")
obs, _ = env.reset(seed=7)
for tick in range(1000):
    action, _ = model.predict(obs, deterministic=True)
    obs, reward, terminated, truncated, info = env.step(action)
    if terminated or truncated:
        break
print(info)
env.close()
```

[双足重建脚本](biped/build.py) 和 [四足重建脚本](quad/make_scene.py) 仅作源模型变更时的生成工具，依赖原工作区相邻的 `fit_42/training`。其余上述命令在解压目录中独立运行。不要把关节目标序列直接发送至实机。

## 判定口径

- 每次执行 20 秒，单独静站为 6 秒。实际任务在第一个超过 45° 相对倾角、重心高度低于初始的 70%、检测到足端以外超过 1 N 的触地、或求解错误的控制周期终止。结束标记 timeout 表示计时跑满。运动任务还需沿指令方向累计进度为目标的 80%–120%、横向累计偏移不超过 0.20 m、航向误差峰值不超过 30°、各足至少 4 次有效前摆。转向最后误差不超过 15°。停走要求第 5.5 至 8 秒重心平面位移小于 45 mm。独立静站水平漂移小于 20 mm。
- 基准表每 20 ms 采样一次姿态与足底载荷。迈步计数以足底载荷低于 1 N 连续至少两帧、相对初始姿态足部标记上升至少 1.5 mm、沿当时机头方向前移至少 4 mm 为准。足部标记只用于初筛，直行另以 1 ms 精度验证整脚离地。驱动力矩直接读取每个物理步的 `actuator_force`，单位传动比。位置目标变化限制每 20 ms 最多 2.4°。记录的速度误差与力矩达限分开统计。
- 直行速度为 0.05、0.08、0.12 m/s。转向在第 4–9 秒以 ±0.15 rad/s 行进，走停任务在第 5–8 秒速度命令为零。侧推在第 6 秒附近、间隔 0.08 秒的四种步态时机出现，向左或右施加 100 ms 横向力，按整机质量归一为 0.04、0.08、0.12 m/s 等效速度变化。起步初速 10 组用同一随机种子生成。
- 标准限矩按 0.9 至 0.4 逐档缩小。延迟测试保留上一目标 10 或 20 ms。低摩擦测试取 0.5。组合取 0.9 倍力矩、10 ms 和摩擦系数 0.5。额外载荷 100 / 250 / 500 g 加在躯干原质心，惯量按 30 mm 半径实心球估算，参考控制器仍使用标称质量。它只反映对质量误差的敏感度。
- 三种随机动作强度分别为 ±0.5°、±1°、±2°，每 100 ms 独立均匀抽样，先加到目标再执行限速，种子 1860–1865。角度区间来自各机型平地步态，宽度和来源不同。在基准表里出区单独计数，严格训练环境则在出区时终止。超出该区不等于发生碰撞。总通过数是这批任务的计数，不是概率估计。
- 上台阶为宽 4 m、长 3 m 的平台，高度分别为 3、6、10 mm，基准前缘 X = 0.50 m。补充测试中边缘另置于 X = 0.434、0.462、0.479、0.489、0.512、0.521、0.539、0.566 m。控制器不读取台阶位置。四足抬脚扫描与边缘复测独立于 75 组基准。
- [tests.csv](results/tests.csv) 汇总总体运动和驱动指标。[actuators.csv](results/actuators.csv) 汇总 9 组轨迹的各轴统计。[policies.csv](results/policies.csv) 记录 48 次 PPO 测试及 16 次零修正基线。三组种子使用相同评估工况，结果存在相关性。动力学和策略训练会受库版本、浮点实现及机器影响。
- 逐项输出位于 `results/biped` 和 `results/quad`。NPZ 的 t 是秒，qpos 前七项为基座坐标和四元数，之后为关节弧度。ctrl 是 50 Hz 目标角，applied_ms 是每控制周期内 20 个已限幅扭矩样本，tau 取每个周期各轴的最大绝对值。loads 是接触法向力，feet 是 site 的世界坐标。首帧是起始状态。MuJoCo 步后的派生变换和接触量对应刚完成物理步的起点，和积分后位置最多相差 1 ms。

## 资产与来源

沿用当前工程的 SM30BL 适配件、机身和腿部模型，删除头颈五轴，并为四足重新设计机架与关节分布。源自 [Pollen Robotics 的 MicroDuck](https://github.com/pollen-robotics/microduck_rl) 的模型及其改件沿用 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/)，另附[上游模型署名说明](licenses/UPSTREAM_MODELS.md)与[上游 Apache 2.0 许可](licenses/UPSTREAM_APACHE_2_0.txt)。
