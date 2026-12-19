# MicroDuck 原版与 SM30BL 版的膝关节负担

**带头 15 轴版走路确实吃力。去掉头颈后，10 轴双足已经有一定步行余量。** 官方整机轻、腿短、膝轴离支撑力作用线也近。即使不迈步，三台机器膝关节的出力需求就有明显差异。下面分别列出模型计算、官方原型机实走数据和自制机的步行复测。

![三个模型的等比例侧视简图](knee_load.png)

## 同一方法计算站立负担

| 模型 | 质量 | 大腿 / 小腿轴距 | 膝关节有效力臂 | 左右膝平均所需扭矩 | 相对官方 |
| --- | ---: | ---: | ---: | ---: | ---: |
| [Pollen 的仿真模型](../sources/microduck/scene_allcollisions.xml) | 0.821 kg | 42.0 / 42.0 mm | 18.4 mm | 0.064 N·m | 1.00 倍 |
| [轻量双足](../platform_compare/biped/scene.xml) | 2.341 kg | 72.2 / 71.2 mm | 29.6 mm | 0.281 N·m | 4.39 倍 |
| [带头 15 轴](../fit_42/training/model/scene.xml) | 3.518 kg | 72.2 / 71.2 mm | 34.1 mm | 0.530 N·m | 8.28 倍 |

[Pollen 产品规格](https://pollen-robotics.com/microduck/press-kit/#specs)标称身高 25 cm、低于 800 g。项目采用的[官方模型固定版本](https://github.com/pollen-robotics/microduck_rl/tree/5cb94acc14fdaeca0e0e2b20e076b18761db0aaf/src/mjlab_microduck/robot/microduck)载入后为 820.658 g。二者有差别，计算全程保留各模型的原有质量。SM30BL 版按每颗 102 g 及电池电控 250 g 预留，尚未实称。

[计算脚本](stance.py)以各自站立关键帧为准，在两脚中心线各施加一道竖直反力。前后位置均取整机重心投影，左右按重心侧向位置分配，设重力加速度为 9.80665 m/s²。不求解接触压陷，忽略摩擦、柔性、关节加速度和额外的双腿内力。关节需要承担的静态扭矩等于重力补偿项减去两道支撑力的广义力。用叉积逐个复核膝关节，六维浮动基座平衡残差小于 10⁻¹⁰。结果见[各轴明细](stance.json)。图中力臂按膝轴方向投影，足底高度以各自的脚部标记点为参照。

单脚承重时，若仅考虑全部体重产生的竖直力，支撑力的作用线每远离膝轴 10 mm，官方模型的外力矩约增加 0.080 N·m，轻量双足约 0.230 N·m，带头版约 0.345 N·m。带头版将这道力的力臂从 34 mm 减到 25 mm，按此简化条件可少约 0.31 N·m。实际还要考虑小腿自重、水平力、惯性和脚底压力中心移动。这里没有验证新的站姿。

## 官方还剩多少力气

[Pollen 对量产版的说明](https://github.com/pollen-robotics/microduck_rl#actuator-model)指出，两髋俯仰、两膝和颈俯仰共 5 处采用 XL330-M288-T 金属齿版本，V4 固件位置控制下有 1 A 供电侧限流。其他关节使用塑料齿版本。训练引入电压、反电动势、摩擦、压降和延迟。原始 XML 中的 ±0.96 N·m 无法代替这些约束。[ROBOTIS 标准款规格](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/#specifications)列出 18 g、5 V 堵转 0.52 N·m，这两个数也不宜直接套给定制金属齿膝关节。

可以估一个理想上界帮助理解量级。按 [BAM 供电侧限流方程](https://raw.githubusercontent.com/Rhoban/bam/xl330m288t-mg/docs/identification/current_limit.rst)及[金属齿模型参数](https://raw.githubusercontent.com/Rhoban/bam/xl330m288t-mg-rl/bam/params/xl330m288t-MG/m6.json)，在模型假设电压 7.4 V、零转速、供电侧限流 1 A 下，忽略摩擦时的电机侧折算扭矩上界为 kt × √(V × I / R) ≈ 0.605 N·m，kt 取 0.353307，R 取 2.523832 Ω。此数只用于理解瞬时量级，不提供持续额定、实际输出、走路余量或供电建议。转速、摩擦、瞬时电压和热限制会改变实际可用值。

### 官方 Alpha 样机的实走记录

Pollen 在[里程计测试](https://pollen-robotics.com/microduck/blog/microduck-odometry/)中报告 20 个路段合计 47.5 m。我从其[公开数据集](https://huggingface.co/datasets/pollen-robotics/SLAM_JJ_Salon_with_GT)的两份状态日志中读取关节电流，并用外部相机的躯干轨迹筛选持续前进的片段。两份记录来自同一台 Alpha 原型机，策略为 velstand。以下统计由本次独立计算得到。

| 取样条件 | 状态帧数 | 左膝电流中位 / 95 分位 / 最大 | 右膝电流中位 / 95 分位 / 最大 |
| --- | ---: | ---: | ---: |
| 前进 21 段 | 1777 | 74 / 242 / 933 mA | 89 / 423 / 1066 mA |
| 段均速 0.06–0.10 m/s 的 2 段 | 186 | 67 / 265 / 740 mA | 98 / 410 / 531 mA |

这里的 21 段是在日志内重新按前进方向和相机覆盖切分，和 Pollen 的 20 个里程计路段定义不同。电流来自[实机驱动读取的绝对值](https://github.com/pollen-robotics/microduck/blob/95a7e91725b4c079a6ee6ba0a018c8b08e2a7e46/duck-control/src/bus.rs#L563-L564)，约 50 Hz。典型读数和短时高峰相差很大，采样也可能漏掉更短的峰值。日志没有提供这台机器各关节的持续额定扭矩和同步测功数据。不能将 423 mA 除以不同版本的 1 A，就声称还剩 58% 的扭矩。官方原型机、量产舵机配置、项目固定版本的仿真模型是三份不同证据。

- 筛选时去除重复时间戳，保留 walk 模式且无跌倒、松力、被提起标志的记录。前进指令大于 0.04 m/s，侧向小于 0.025 m/s，偏航角速率小于 0.25 rad/s，另有躯干高度和姿态筛选。连续指令至少 1 秒，状态间隔不超过 0.12 秒。
- 每段至少 6 个相机位姿，首末覆盖至少 0.8 秒及该段 60%，中间空档最多 0.5 秒。用位置沿平均朝向的线性拟合求速度，只取速度高于 0.04 m/s 的片段，统计首末相机观测间的独立时间戳样本。相机误差约为厘米级。两段近似同速数据只适合辅助判断。
- [筛选脚本](real_walk.py) · [时间段与段均速](segments.csv) · [所选电流样本](alpha_forward.csv) · [各轴分位数](alpha_summary.json)。数据来源为 Pollen Robotics，版本 e09e9f5e48db40baf059c157a12d804c033b6509，按 [Apache 2.0](https://www.apache.org/licenses/LICENSE-2.0) 使用。原日志经去重、筛选、合并及增加速度估算。

## 自制版本的扭矩压力测试

[飞特 SM-30BL-C001 A/2](https://ftservo.github.io/ftservo-wiki/products/models/sm-30bl-c001/main/)在 12 V 下额定 10 kgf·cm，堵转 30 kgf·cm。这里把额定值 0.980665 N·m 作为仿真硬上限。这样的设置可能低估短时可用的峰值，同时缺少实机温升、带载速度、压降和回差标定。达限表示达到所设仿真上限。

| 约 0.08 m/s 平地行走 | 20 秒前进 | 最高单轴 RMS | 达限最多的单轴时间占比 | 降低扭矩上限后的情况 |
| --- | ---: | ---: | ---: | --- |
| [带头版，排除两处凸包误碰](fit42_recheck/README.md) | 1.635 m | 0.675 N·m | 33.59% | 95% 时走满但侧移 151 mm，90% 时 5.16 秒髋偏航超出训练范围 |
| [轻量双足](../platform_compare/results/tests.csv) | 1.604 m | 0.468 N·m | 2.89% | 80% 时走 1.482 m，70% 时只走 0.705 m |
| [四足](../platform_compare/results/tests.csv) | 1.622 m | 0.329 N·m | 0% | 50% 时走 1.581 m，40% 时机身触地 |

带头版使用原 PPO 权重，仅在内存排除两处碰撞误判。轻量版与四足沿用各自的参考步态。三者的控制器、合格条件及跨步阶段不同。降低扭矩上限后的表现可以判断当前动作对出力的敏感度，不能直接换算成可加多少负重或连续工作多久。上轮的[跳跃测试](../platform_compare/jump_review/README.md)还受起跳速度与指令时序影响。[一项独立仿真预印本的第 27 页](https://arxiv.org/pdf/2611.39991#page=27)也报告了 XL330 版本四次起跳训练均未离地。这一结果没有覆盖所有控制方式或新硬件。

## 复算

在项目根目录以原仿真环境运行以下命令。相机与关节数据首次运行会下载约 152 MB 到指定缓存目录，并核对六个文件的 SHA-256。图表用 Pillow 和 macOS 冬青黑体。另见[15 轴复测说明](fit42_recheck/README.md)。

```sh
python official_margin/stance.py
python official_margin/plot.py
python official_margin/real_walk.py /tmp/pollen_alpha_logs
python -B official_margin/fit42_recheck/recheck.py
```
