# 六件外壳 · 有限元拓扑优化工作记录

[仿真说明](../README.md) · [试验结果与限制](../review.md) · [拖动查看各轮密度场](../density.html) · [实体对照](../overlay.png)

## 独立复核旧孔

geometry 目录只含对照用几何及两个脚本，按下列命令可单独核算三维差集和交集。先复制到工作副本，输出会重写 geometry/topo/restore.json。P6B、P6D、P6E、P6F 网格依次对应 sha256_BDEF。核算需要 NumPy、Trimesh、SciPy 与 manifold3d。装配坐标网格不用于打印。

```sh
python -B geometry/topo/restore.py
```

## 原始求解记录

- [面板](face/README.md)、[躯壳](body/README.md)和[下喙](bill/README.md)共用同一组结果。相同零件的说明沿用 P6E 名称。
- 头壳 head/v38、head/v59 对应轻量与加强版。fieldL.npz、fieldR.npz 中 xyz 为单元中心，fixed 为保留掩码，rho 为逐轮密度。traceL.json、traceR.json 记录载荷、相对刚度、目标、密度变化和导数核对。v38_30 左与 v38_40 右为 P6E，v59_73 双侧为 P6F。后缀代表提取阈值的百分数。selected 和 firm 含最终轮廓及间距检查。
- [P6D 回归](comparison/P6D_results.csv)、[P6E 回归](comparison/P6E_results.csv)、[P6F 回归](comparison/P6F_results.csv)逐行保留各次结果，both 为站稳并通过几何复核，strict 为更严格的关节判据。

## 在原始工程副本中复算

单独运行仿真或三维旧孔核算无需原工程。重做拓扑优化、制图和切片的脚本沿用原项目相对路径，需要原工作区中的 P6B_FDM、P6C、P6D_FDM、light、head_review 和本地切片环境。将本目录下各研究子目录放回 p6dev/topo 的副本。CuraEngine WASM 和打印机定义未重复分发。图表还使用 macOS 字体、Pillow、Shapely、scikit-image 与 contourpy。以下操作会更新副本中的求解记录。

进入 p6dev/topo/head 后执行以下命令。其余三组见各自说明，仿真同步见 sim/sync.py 与 strong/sim/sync.py。

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
c++ -O3 -std=c++17 -fPIC -shared spd.cpp -o spd.so -framework Accelerate
for side in L R
do
  python -B simp.py "$side" 38
  python -B simp.py "$side" 59
done
python -B batch.py LR
python -B tune.py L
python -B check.py 0.8 v38_30 v38_40 v59_73
python -B choose.py
python -B firm.py
```
