# MicroDuck P6G · 拓扑优化计算档案

**此目录含未采用的候选，不能整目录送印。** 装机请使用 P6G_FDM 中的清单与同名打印件。逐件审核见[对照表](逐件取舍.csv)及[验证报告](review.md)。

## 查阅顺序

1. 从 joint、core、leg、neck 的 README.md、summary.json 和求解记录查看各组的材料恢复、约束、灵敏度校验与网格复核。候选目录中的 print 含 21 种候选，采用情况由 test/changes.json 的 adopt 和最终清单决定。本包裁去大量中间试切 STL，脚本在原工作区副本中可再生。
2. shell 保存上轮六件的源脚本与密度记录，沿用头壳加强版。其说明中的上一级路径指原 P6F_Sim，当前包另附 shell/geometry 的旧孔复核文件。baseline 是 P6F 的 27 件打印底模。
3. slicing 下对比同参数单件切片。trials 收录本轮全部 21 种主候选，final 为最终选择。其余件数与多次分盘计数以完整打印包为准。
4. test 下有旧版和新版每条起身的结果，matched 记录把新轨迹上发生几何相交的帧放回旧模型核对的结果。first 为排查舵盘问题的中间版本，不能当作最终整机数据。
5. integration 中保存质量及坐标同步、装配路径验证、止挡复核、同姿态惯量和行走评估等脚本。SIMP 的密度变量表示可设计单元的材料占用，切片填充率另设。使用有限个静载和数值网格，无法证明全局最优。

## 复算环境

这是原项目的研究补充。求解和加工脚本需要放回原工程副本的 p6dev/alltop 相应位置，保留 compact_small、agile_hardware、fit_42、p4dev、p6dev/topo/strong 和 P6 历史参考件。integration 内的文件对应 alltop 根目录及其子目录。工作流基于 macOS、Python 3.12、Accelerate、SciPy、Trimesh、manifold3d、Shapely、scikit-image 及本地 CuraEngine WASM。切片引擎、编译产物和第三方源码不重复打包。图像重绘还用到 VTK、Pillow 和中文字体。部分试验脚本会写回工作目录，请在副本操作。

运行整机仿真无需历史工程，使用独立的 P6G_Sim。原模型及改制许可见 licenses。
