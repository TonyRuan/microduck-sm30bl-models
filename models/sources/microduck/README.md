# Pollen Robotics Microduck 机械参考

本目录保留了官方训练仓库在提交 `5cb94acc14fdaeca0e0e2b20e076b18761db0aaf` 的 43 个原始网格、全碰撞 MJCF 场景及其描述文件。[官方固定版本](https://github.com/pollen-robotics/microduck_rl/tree/5cb94acc14fdaeca0e0e2b20e076b18761db0aaf/src/mjlab_microduck/robot/microduck)

发布方 Pollen Robotics 说明其开放源代码声明涵盖软件。该仓库的 `config_mjcf_allcollisions.json` 表明仿真导出会省略舵机支架、螺钉、部分电子件、线缆等，并有网格简化。模型可供重建设计时提取形状、装配位置和运动轴。使用 CAD 时，请将原始 STL 的坐标乘以 1000，从米换算为毫米。[官方产品资料](https://pollen-robotics.com/microduck/press-kit/)

`neutral-geometry.json` 为本项目生成的索引。其单位为毫米、度，使用躯干局部坐标系，零位时方向和 MJCF 世界坐标一致，原点相对 MJCF 世界坐标向上移动 120 mm。每个可视零件的 4×4 矩阵作用于以毫米为单位的列向量。每个关节均列出官方轴、角度范围和对应的舵机实例。舵机实例按原装舵机网格的局部 X 轴与铰链共线关系匹配；头部翻滚轴与对应舵机网格中心线相差约 0.1 mm。

原始 STL 版权归 Pollen Robotics，按 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) 发布。其余所收录上游文件按 Apache 2.0 发布，条款见同目录 `LICENSE` 和 `LICENSE-MODELS.md`。原始文件按上游原样保存。
