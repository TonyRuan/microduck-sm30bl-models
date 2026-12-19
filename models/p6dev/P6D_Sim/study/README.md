# P6D 结构筛查资料

[仿真包说明](../README.md) · [载荷和局限](../review.md)

这里保存了研究脚本与原始筛查记录。脚本按原工程的 p6dev/light 相对结构工作。如需运行几何脚本，将这里的内容复制到原工作区的 p6dev/light 副本，保留原始 P6B_FDM、P6C、head_review 及其他目录。仿真包中的运行、测试和复核不需要原工程。几何计算环境还用到 Shapely、Pillow 和 NumPy，切片基于本地 CuraEngine WASM 和 Cura 定义文件，未在此重复分发。

- head/energy_1.0_0.8_5.0 中的两个 head_*.json 是所选窗口，geometry 文件记录保护区间距和 STL 哈希，metrics 是两档复核数据。用 head/build.py 从窗口重建几何。头部先用 struct/screen.py 的 base L 1.0 等参数生成原壳应变场，head/optimize.py 的 solve 函数接受 meshes=(1.0,0.8) 和 limits=(5.,)。spd.cpp 在 macOS 下可用 c++ -std=c++17 -fPIC -shared spd.cpp -o spd.so -framework Accelerate 编译。默认无加速时使用 SciPy。v1 数据用于对照已淘汰的较大开窗。
- [面板筛选](face/screen.json)保留 81 个组合，selected 记录最终参数和细网格刚度比值。设计程序为 face/design.py。
- [下喙](bill/README.md)与[躯壳](body/README.md)各附备选、试配和筛查数据。文中样件与中间几何由对应脚本在源工作区生成。6 mm 绑带仅为惰性试配备选，未改动正式绑带。
- sim/sync.py 在原工程内先用 CAD 环境传入 geom 生成装配网格和变更记录，再用 MuJoCo 环境运行以更新惯量与预载。envelope.py 复查窗口顶点离地，dynamics.py 比较等效惯量。assembly 中的路径按原工程位置执行，分步图另需 MuJoCo 图形后端和中文字体。
