# 变更记录

本文件记录 MicroDuck 模型工作区的版本演进，以及 2026-12-20 的目录整理、Git LFS 迁移与公开发布。

## 仓库整理与 Git LFS 迁移 · 2026-12-20

- 新建 `models/` 收纳原有全部模型、源码、验证数据、发行 ZIP 与说明；保留兄弟目录相对位置，原 README 与脚本相对链接不受影响。
- 原根 `README.md` 保留为 `models/README.md`；根目录新增总入口 `README.md`。
- 新增 `docs/VERSIONS.md`（版本时间线与各阶段结论）、`docs/MODELS.md`（`models/` 逐项索引）、`docs/INVENTORY.csv`（顶层统计）、`docs/ARCHIVE_SHA256SUMS.txt`（根级发行包校验值）。
- 新增 `docs/GIT_COMMIT.md`（提交规范与 Git LFS 策略）与 `docs/COMMIT_LOG.md`（实际提交记录）。
- 清理 8 个 `.DS_Store` 文件；移除原根目录空占位目录 `MicroDuck_P2/`（P2 实际内容在 `models/p2study/MicroDuck_P2/`）。
- 清理 `.git` 中 15 GB 的 Codex 临时 checkpoint 悬空对象，建立干净提交历史。
- 配置 Git LFS 跟踪约 23.5 GB 二进制资产（STL/STEP/3MF/GLB、NPZ/NPY、ZIP、视频、图片等）；`.gitignore` 仅保留系统/缓存/日志等可再生产物。
- 仓库设为公开：<https://github.com/TonyRuan/microduck-sm30bl-models>。

## 模型迭代历史（按原工作区记录）

### 2026-12-13/14 · P6 系列（`models/p6dev/`）

- **P6I（最新）**：双膝让位复核。相对 vol3 仅替换左右小腿；小腿-大腿名义间隙 0.950 mm、小腿-F01 1.088 mm；打印件净重 1,017.71 g，整机估重 3,294.66 g。仅建议断电局部试配，不建议整机批量打印或上电复现起身。
- **P6H**：双膝让位试配包（打印件 1,017.77 g，整机 3,294.72 g）；由 P6I 接续。
- **vol3**：全机 27 种装机件拓扑优化，采用 19 种 61 件；整机约 3,294.98 g，较 P6G 减 52.04 g。
- **P6G**：全机拓扑计算档案与分阶段试装包（13 分盘、83 件；净重 1,070.07 g，整机 3,347.02 g）。
- **P6F**：头壳加强版（净重约 196.98 g，整机 3,369.11 g）。
- **P6E**：轻量壳体系列（外壳净重约 192.71 g，整机 3,364.85 g）。
- **P6D**：六件外壳开窗/轻量化试装。
- **P6C**：闭环起身与二次自救（最终独立仿真 64/64，扩展压力 38/48，仅仿真）。
- **P6B / P6**：无护架跌倒起身八姿势；左踝首件打印包。
- **P5**（`models/p5dev/`）：无护架起身实验；16 组留出测试 11 次回到站立、0 次同时满足角度与正功检查；仅适合仿真。
- **P4**（`models/p4dev/`）：无护杠主机与护杠对照；首件包、电池托、结构减重；自主起身/跑跳未达整机放行。
- **P3**（`models/p3dev/`、`p3train/`、`MicroDuck_P3_Sim_R1/`、`p3study/`）：工程样机与动作训练 R1；行走/小跳可作仿真起点，起身轨迹有嵌入干涉并默认禁用。

### 2026-12-12 · 42.3 cm 主线、研究与 P1/P2

- **P2**（`models/p2study/`）：低踝步行试验版，双踝内收 10 mm、脚跟浅斜面；先验证单腿。
- **P1**（`models/release15/`）：打印与装配正式包（分盘 3MF、装配视频、GLB、验证报告）。
- **Balance15**（`models/balance15/`）：全身承重构型试验，优先验证方案。
- **Simple15 / form15**（`models/form15/`）：15 轴直驱，脚内收 4 mm，上喙一体圆唇。
- **Function15**（`models/function_first/`）：保留 15 轴与操作能力，加入腹轨、闭喙支撑弓、颈根减速、膝助力的评估。
- **Agile Duck**（`models/agile_hardware/`）：15 轴与 11 轴轻头结构优化两版工程包。
- **低负荷步态**（`models/duck_torque/`）：fit_42 原厚度版与轻量版稳态步态/PPO 对比，全轴扭矩均方和下降约 26%。
- **减重复盘**（`models/weight_review/`）：3.518 kg → 3.458 kg 头部方案 / 3.386 kg 整机方案；一体面板打印包与 27 次步行对照。
- **平台对比**（`models/platform_compare/`）：双足/四足同尺度对比与跳跃复查；建议优先验证 12 轴四足单腿样机。
- **膝关节负担**（`models/official_margin/`）：官方 0.821 kg 模型、轻量双足与带头 15 轴版的静载对比与实走日志统计。
- **装配修订 fit_42**（`models/fit_42/`）：解决 review_42 的 14 处装入问题；整机零位 230.32 × 257.20 × 422.91 mm，整机估重 3.5176 kg。
- **装配审查 review_42**（`models/review_42/`）：发现 14 处装入路径问题，保留左踝首件包与审查数据。
- **42.3 cm 缩小版**（`models/compact_small/`）：230.3 × 257.2 × 422.9 mm；含平衡/步行 RL 与左脚踝首件。
- **47.6 cm 紧凑版**（`models/compact/`）：1.80× 官方外形基准的家用 FDM 版，整机约 3.33 kg。
- **开放骨架版**（`models/outputs/`、`models/work/`）：高 715.8 mm、约 3.43 kg，整机 STEP 含 153 个实体。

基础来源：Pollen Robotics MicroDuck（Apache-2.0 软件/MJCF，派生模型 CC BY-NC-SA 4.0）与飞特 SM-30BL-C001 A/2 规格资料，位于 `models/sources/`。
