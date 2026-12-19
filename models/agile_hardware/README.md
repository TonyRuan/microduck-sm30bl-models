# SM30BL 双足机器鸭 · 结构优化

[结构对比与边界](kit/RESULTS.md) · [试装与仿真使用说明](kit/README.md) · [首件排版](kit/left_ankle_and_gauges.3mf) · [两版完整工程包](SM30BL_Agile_Duck.zip)

![左为全部 15 轴，右为 11 轴轻头，同一比例](variants.png)

## 项目复核入口

- [头壳及喙](head/README.md)、[头架](frame/README.md)、[固定座与叉架](joint/README.md)、[足底力臂](levers/README.md)、[单轴颈根](pod/README.md)、[颈部干涉与装入](pod/CHECK.md)。
- [冻结参数对照](forward/README.md)和[轻头独立诊断](diagnostic/README.md)分开。两者都用自由基座。旧版 duck_torque 的首版建议早于本轮结构测试。
- 在工程根目录使用原 CAD 环境运行 agile_hardware/pod/design.py，再用 bash agile_hardware/pod/cut.sh 复切。头壳、关节与内部桥件复算各见对应目录。完成后按顺序运行 build.py（CAD 环境）、trim.py、bench.py、forward.py --crosscheck、pod_probe.py、derate.py、audit.py full、audit.py pod、audit.py pod agile_hardware/diagnostic/pod.npz（后八条用项目 RL 环境，均在脚本前加 agile_hardware/）。poses.py 和 Blender 的 render.py 生成对比图。
- release.py 用 trimesh、lxml、manifold3d 汇总打印件、清单与便携网格。kit 中的说明、图示、视频、残差环境和试验报告独立保存。旧项目原件保留。
