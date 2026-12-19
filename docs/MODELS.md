# `models/` 资料索引

`models/` 保留原工作区的全部内容与相对目录结构，共约 23 GB、38,000 余个文件。下表按用途列出顶层目录与文件；精确文件数与字节级体积见 [INVENTORY.csv](INVENTORY.csv)。

> 兼容性说明：原工作区的根目录即现在的 `models/`。各版本 README 中的相对链接、脚本中的相对路径（如 `../fit_42/...`、`../../p5dev/...`）均未改动，仍以 `models/` 为工程根目录使用。

## 入口文档与清单

| 路径 | 说明 |
| --- | --- |
| `models/README.md` | 原根目录 README：42.3 cm 装配修订版（fit_42）总览、历史版本对照、数字验证与许可 |
| `models/BOM.csv` | 开放骨架版整机 BOM |
| `models/MicroDuck_P4_关节电机询价单.txt` | P4 阶段一体式无刷关节模组选型询价单（约 3.4–3.7 kg 双足，先买 1 颗测试） |

## 基础资料与生成器

| 目录 | 体积 | 入口 | 内容 |
| --- | ---: | --- | --- |
| `models/sources/` | 29 MB | [sources/microduck/README.md](../models/sources/microduck/README.md) · [sources/servo/README.md](../models/sources/servo/README.md) | Pollen Robotics 官方 MicroDuck 仿真模型/许可，飞特 SM-30BL-C001 A/2 规格与图纸 |
| `models/work/` | 0.6 MB | [重建说明](../models/work/重建说明.md) | 关节/机架/外壳建模脚本与重建顺序 |
| `models/outputs/` | 50 MB | — | 开放骨架版输出：整机 STEP/GLB、首件、打印 STL、BOM 与各类验证 JSON |

## 42.3 cm 主线与机械发行

| 目录 | 体积 | 入口 | 内容与状态 |
| --- | ---: | --- | --- |
| `models/compact/` | 426 MB | [README](../models/compact/README.md) | 47.6 cm 紧凑版 SM30BL · 家用 FDM；1.80× 官方外形基准；历史版本 |
| `models/compact_small/` | 705 MB | [README](../models/compact_small/README.md) | 42.3 cm 缩小版（15 × SM30BL）；含 `simulation/` 平衡 RL 与 `walking/` 步行验证 |
| `models/review_42/` | 209 MB | [README](../models/review_42/README.md) | 42.3 cm 实打印前审查：35 次合拢中 14 处待解决，保留作对照 |
| `models/fit_42/` | 293 MB | [README](../models/fit_42/README.md) | 42.3 cm 装配修订版：修正 14 处装入问题，交付双髋试装包、整机打印包、独立 RL 包与验证数据 |

## 平台、载荷与步态研究

| 目录 | 体积 | 入口 | 内容与状态 |
| --- | ---: | --- | --- |
| `models/platform_compare/` | 105 MB | [README](../models/platform_compare/README.md) | 双足（10 轴）与四足（12 轴）同尺度对比、跳跃复查、150 次基准测试 |
| `models/official_margin/` | 0.4 MB | [README](../models/official_margin/README.md) | 官方模型 / 轻量双足 / 带头 15 轴版的膝关节负担与实走日志统计 |
| `models/weight_review/` | 11 MB | [README](../models/weight_review/README.md) | 减重复盘：头部 3.458 kg 与整机 3.386 kg 方案、一体面板打印包、27 次步行对照 |
| `models/duck_torque/` | 224 MB | [README](../models/duck_torque/README.md) | 低负荷步态与 RL（fit_42 原厚度版 + 轻量版对照）；含扭簧膝助力对照研究 |

## 结构构型研究（与 P1 并行）

| 目录 | 体积 | 入口 | 内容与状态 |
| --- | ---: | --- | --- |
| `models/agile_hardware/` | 208 MB | [README](../models/agile_hardware/README.md) | Agile Duck 结构优化：完整 15 轴与 11 轴轻头两版完整工程包，含 pod/forward/diagnostic |
| `models/function_first/` | 358 MB | [README](../models/function_first/README.md) | Function15：保留完整头颈操作能力；圆弧腹轨、闭喙支撑弓、颈根两级减速、可拆膝助力评估 |
| `models/form15/` | 316 MB | [README](../models/form15/Simple15/README.md) | Simple15：15 轴直驱，换两小腿连接件与左右头壳，脚内收 4 mm，上喙一体圆唇 |
| `models/balance15/` | 177 MB | [README](../models/balance15/study/README.md) | Balance15 承重构型试验：优先验证方案，恢复原脚位、无新增零件 |

## P1–P5 迭代

| 目录 | 体积 | 入口 | 内容与状态 |
| --- | ---: | --- | --- |
| `models/release15/` | 377 MB | [P1 README](../models/release15/MicroDuck_SM30BL_P1/README.md) | P1 打印与装配正式包：分盘 3MF、装配手册与视频、GLB、验证报告 |
| `models/p2study/` | 388 MB | [P2 README](../models/p2study/MicroDuck_P2/README.md) | P2 低踝步行试验版：踝内收 10 mm、脚跟浅斜面；先验证单腿 |
| `models/p3dev/` | 291 MB | [P3 README](../models/p3dev/MicroDuck_SM30BL_P3/README.md) | P3 工程样机、左踝首件、push/quick/structure 等子研究 |
| `models/p3train/` | 168 MB | [README](../models/p3train/README.md) | P3 动作训练包 R1：步行、小跳、纠偏与起身（起身默认禁用） |
| `models/MicroDuck_P3_Sim_R1/` | 147 MB | [README](../models/MicroDuck_P3_Sim_R1/README.md) | P3 动作训练包 R1 的独立解压副本 |
| `models/p3study/` | 0.1 MB | [topology README](../models/p3study/topology/README.md) | P3 拓扑与质量/惯量研究 |
| `models/p4dev/` | 918 MB | [P4 README](../models/p4dev/MicroDuck_SM30BL_P4/README.md) · [首件包](../models/p4dev/P4_First_Print/README.md) | P4 无护杠主机与护杠对照、电池托、结构减重、恢复/跑跳实验、首件包装 |
| `models/p5dev/` | 539 MB | [P5 README](../models/p5dev/MicroDuck_P5/README.md) | P5 无护架起身实验：独立测试、逐段力矩与干涉记录；仅适合仿真 |

## P6 系列（`models/p6dev/`，约 16 GB）

| 子目录 / 文件 | 内容与状态 |
| --- | --- |
| `p6dev/README.md` | P6 总览：无护架起身复核，髋部扫掠让位建议、收颈减重力矩与局部搜索评估 |
| `p6dev/P6/`、`P6.zip` | P6B 无护架跌倒起身（八姿势、三处弹性承力面）；`RUN.md` 复算说明，含视频/数据/训练入口 |
| `p6dev/P6_First_Print/`、`P6_First_Print.zip` | P6 左踝首件包：量规与左踝、左小腿、左脚掌试配 |
| `p6dev/P6C/`、`P6C.zip` | P6C 闭环起身与二次自救（64/64 最终独立测试，扩展 38/48；仅仿真） |
| `p6dev/P6D_FDM/`、`P6D_Skins/`、`P6D_Sim/` 及 ZIP | P6D 外壳试装版：六件外观件开窗/轻量化与对照 |
| `p6dev/P6E_FDM/`、`P6E_Skins/`、`P6E_Sim/` 及 ZIP | P6E 轻量壳体系列（密度场开窗） |
| `p6dev/topo/strong/` 及 `P6F_*` ZIP | P6F 头壳加强版与拓扑计算记录 |
| `p6dev/alltop/` | P6G 全机拓扑优化计算档案（`P6G_Study/`）、分阶段试装包（`P6G_FDM/`）、仿真环境（`P6G_Sim/`）及分盘/审核数据 |
| `p6dev/shell_audit/`、`Shell_Study.zip`、`Shell_Trial.zip` | 壳体审计与试装研究 |
| `p6dev/vol3/` | 27 种装机件拓扑优化；`MicroDuck_SM30BL_fit/` 为试配打印基线（19 种优化件 + 8 种沿用 P6G） |
| `p6dev/p6h/` | P6H 双膝让位试配包（含 P6H_FDM/Sim 等；由 P6I 接续） |
| `p6dev/p6i/` | **最新 P6I**：`P6I_FDM/` 试配打印包、`P6I_Sim/` 仿真复核、`P6I_shins/` 左右小腿替换件及评估脚本/日志/视频 |
| `p6dev/` 其余文件 | 顶层建模、切片、复验脚本（`*.py`、`*.sh`）、几何/切片/力矩数据（JSON/CSV/NPY）与中间目录（`landing/`、`stop/`、`spring/` 等），均保留原样供追溯 |

## `models/` 根级发行 ZIP

| 文件 | 体积（约） | 说明 |
| --- | ---: | --- |
| `MicroDuck_SM30BL_机械设计包.zip` | 23 MB | 开放骨架版机械设计包（`MicroDuck_SM30BL/`） |
| `MicroDuck_SM30BL_强化学习仿真包.zip` | 24 MB | 42.3 cm RL 仿真包（`MicroDuck_SM30BL_RL/`） |
| `MicroDuck_SM30BL_步行验证与强化学习包.zip` | 61 MB | 42.3 cm 步行验证与 RL 包（`MicroDuck_SM30BL_Walk/`） |
| `MicroDuck_SM30BL_紧凑FDM版.zip` | 109 MB | 47.6 cm 紧凑版（`MicroDuck_SM30BL_FDM/`） |
| `MicroDuck_SM30BL_缩小版.zip` | 181 MB | 42.3 cm 缩小版（`MicroDuck_SM30BL_Small/`） |
| `MicroDuck_SM30BL_缩小版_左脚踝首件.zip` | 1.8 MB | 缩小版左脚踝首件 |
| `MicroDuck_左脚拆件打印包_42.3cm版.zip` | 2.4 MB | 42.3 cm 左脚拆件打印包 |
| `SM30BL_Platform_Comparison.zip` | 65 MB | 平台对比 |
| `SM30BL_Jump_FDM_Review.zip` | 80 MB | 平台对比之跳跃/FDM 复查 |
| `MicroDuck_P3_Sim_R1.zip` | 126 MB | P3 动作训练 R1 独立仿真包 |

SHA-256 校验值：见 [ARCHIVE_SHA256SUMS.txt](ARCHIVE_SHA256SUMS.txt)。

## 清理说明

- 已删除散落的 macOS `.DS_Store` 元数据文件（共 8 个）。
- 已移除原根目录下的空占位目录 `MicroDuck_P2/`（4 个空子目录、0 个文件），P2 正式内容保留在 `models/p2study/MicroDuck_P2/`。
- 原 `.git` 中遗留的 15 GB Codex 临时 checkpoint 对象（无任何 commit）已清理；详见 [GIT_COMMIT.md](GIT_COMMIT.md)。
