## 训练与复现

包内 Python 入口以此目录为工作目录，测试环境 Python 3.12、MuJoCo 4.1.0、NumPy 2.5.5、Gymnasium 1.4.0。PPO 试跑使用 stable-baselines3 2.9.2 和 torch 2.15.0。CAD 复核另需 SciPy 和 python-fcl，建议装在单独环境。代码不连接实机。

- 默认训练采用 `DuckEnv(knee_model="strict")`。膝部数字限位外移 6°，两端指令限制在原设计范围内，所有物理步监测越界。超过 0.01° 的控制周期判负并终止，禁止从数值限位获取成功奖励。地面、髋颈止挡和近似实体接触仍在。单独运行 XML 不会加载 Python 里的被动止挡、动态限扭和失败判定。严格训练模式没有承诺其他所有关节和壳体零干涉，最终候选仍要跑网格检查。
- `knee_model="replay"` 与 `run.py new` 保留原 XML 膝限位，用于复现标称回放。诊断脚本 `tools/sensitivity.py` 仅外移两膝 50° 那一端的数值限位并保留完整 18.5 秒，允许观察失败后状态。严格训练会提前判负，三者的结果分开记录。
- 50 Hz 控制、1 kHz 物理、77 维观测、15 维动作。默认相对参考动作输出残差，`--direct` 切到相对现有指令的增量控制。包含仿真质心运动、接触等状态，实机迁移需要观测估计与标定。严格模式 8 秒步行前进 0.391 m，原起身在 3.24–8.54 秒内全部因膝越界终止。通过 Gymnasium 接口、随机种子重放与 256 步 PPO 冒烟测试。八姿势视频使用重新调参的反馈控制器，没有发布新训练的 PPO 权重。
- 主表的 192 条由 120 条标称及扰动、64 条统一限扭、8 条数值限位对照构成。另有 8 条原动作迁移和 80 条分组诊断。压缩包保存标称八条逐毫秒轨迹和视频所用的三个额外轨迹，其余保留汇总、CAD 日志和重跑入口。原始工作区保留完整轨迹。重跑会改写同名输出，请在解压副本中操作。

### 训练环境

```bash
python -m pip install -r P6/simulation/requirements.txt
python rl/selftest.py --jobs 3
python rl/strict_test.py
python -m pip install stable-baselines3==2.9.2 torch==2.15.0
python rl/train.py --task getup --randomize --steps 256
```

### 重建回放、扰动与限扭数据

```bash
python run.py new nominal --jobs 4
python run.py new blind --jobs 4
python run.py new range --jobs 4
python run.py legacy nominal --jobs 4
python tools/steps.py . --jobs 4
python tools/steps.py . --jobs 4 --percent 99 97 96 --folder out/fine_new
python tools/sensitivity.py
python tools/groups.py
```

### 网格与力矩复核

先生成上面的轨迹。可选运行 `python checks/accelerate.py` 在本机编译包围盒加速模块，需要 C++17 编译器。跨平台数值差异会影响接触与动作分支。脚本只读取解压目录内模型，历史对照的 P6G 原始模型在项目内另存。下列命令不使用旧模型重新生成对比。

```bash
python -m pip install -r P6/geom/requirements.txt
python checks/audit.py out/nominal_new --jobs 4
python checks/audit.py out/blind_new out/range_new out/derate_new out/fine_new --no-ground --jobs 4
python checks/audit.py out/sensitivity_new --no-ground --jobs 4
python checks/audit.py out/nominal_legacy --no-ground --jobs 4
python report.py
python tools/trajectory.py
python tools/analyze.py . --out torque_recheck --suites nominal blind range derate fine
```

[可复用控制器对照](data/original_controller/README.md) · [几何和动力学结果](data/results.csv) · [严格模式测试](rl/strict_test.json) · [回放模式自检](rl/selftest.json)

基于 [Pollen Robotics MicroDuck](https://github.com/pollen-robotics/microduck_rl) 改制。模型沿用 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/)，上游授权文件在 P6/licenses。
