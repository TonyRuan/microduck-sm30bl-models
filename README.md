# MicroDuck · SM30BL 模型工作区

GitHub 仓库：<https://github.com/TonyRuan/microduck-sm30bl-models>（公开仓库）

本目录把 MicroDuck（Pollen Robotics 开源外形的 SM30BL 十五轴改版）的多轮迭代模型、验证数据、打印包与说明集中管理。

- **全部模型与原始资料**：收纳在 [`models/`](models/)，目录之间的相对链接和原始工程结构保持不变。
- **版本目录、清单与提交规范**：收纳在 [`docs/`](docs/)。
- **原根目录 README**（42.3 cm 装配修订版说明）已保留在 [`models/README.md`](models/README.md)，其中相对链接仍可原样使用。

## 当前状态

> **最新一轮为 P6I 双膝让位试配包（`models/p6dev/p6i/`）。仅建议做断电局部试配，当前不建议整机批量打印或上电复现起身动作。**

| 用途 | 入口 | 说明 |
| --- | --- | --- |
| 最新试配打印包 | [P6I_FDM](models/p6dev/p6i/P6I_FDM/README.md) | 相对 vol3 仅替换左右小腿；27 种 83 件；打印件净重约 1,017.71 g，含 235 g 电池整机估重约 3,294.66 g |
| 最新仿真与复核 | [P6I_Sim](models/p6dev/p6i/P6I_Sim/README.md) | 双膝让位、质量与起身复核；起身仍依赖数值限位，不能作为上机动作 |
| 小腿替换件 | [P6I_shins](models/p6dev/p6i/P6I_shins/README.md) | 仅左右小腿各 1 件，供 vol3 试配版配套 |
| 拓扑优化试配基线 | [vol3](models/p6dev/vol3/README.md) | 27 种装机件重算并采用 19 种；整机估重约 3,294.98 g |
| P6G 分阶段试装包 | [P6G_FDM](models/p6dev/alltop/P6G_FDM/README.md) | 13 个分盘、83 个装机件；可选拓扑研究档案 [P6G_Study](models/p6dev/alltop/P6G_Study/README.md) |
| 42.3 cm 装配修订版 | [fit_42](models/fit_42/README.md) · [原总说明](models/README.md) | 解决上轮 14 处装入问题的完整机械发行说明 |
| P4 首件包 | [P4_First_Print](models/p4dev/P4_First_Print/README.md) | 量规、单轴/左小腿试配与电池空间验证 |
| P3 动作训练包 | [p3train](models/p3train/README.md) · [R1 仿真包](models/MicroDuck_P3_Sim_R1/README.md) | 步行与小跳可作仿真起点；起身策略存在干涉，默认禁用 |
| P1 打印与装配版 | [MicroDuck_SM30BL_P1](models/release15/MicroDuck_SM30BL_P1/README.md) | 15 颗 SM30BL 直驱的打印、装配手册与验证报告 |

完整版本顺序见 [docs/VERSIONS.md](docs/VERSIONS.md)，逐项资料清单见 [docs/MODELS.md](docs/MODELS.md)。

## 目录结构

```text
.
├── README.md                    # 本总入口
├── CHANGELOG.md                 # 模型迭代与仓库整理记录
├── docs/
│   ├── VERSIONS.md              # 版本时间线与各阶段结论
│   ├── MODELS.md                # models/ 逐项用途与入口索引
│   ├── GIT_COMMIT.md            # Git 提交规范、跟踪范围与资产策略
│   ├── COMMIT_LOG.md            # 实际提交记录（哈希/提交信息）
│   ├── INVENTORY.csv            # models/ 顶层项目文件数与体积统计
│   └── ARCHIVE_SHA256SUMS.txt   # 根级发行 ZIP 的 SHA-256 校验值
├── .gitignore                   # 忽略大体积二进制、缓存与系统文件
├── .gitattributes               # 文本换行与二进制属性
└── models/                      # 全部模型、源码、数据与压缩包（约 23 GB，38,000+ 文件）
    ├── README.md                # 原根目录说明（42.3 cm 版）
    ├── sources/ work/ outputs/  # 官方来源、生成器脚本、开放骨架版输出
    ├── compact/ compact_small/  # 47.6 cm 紧凑版、42.3 cm 缩小版
    ├── review_42/ fit_42/       # 42.3 cm 装配审查与修订版
    ├── platform_compare/ official_margin/ weight_review/ duck_torque/
    ├── agile_hardware/ function_first/ form15/ balance15/ release15/
    ├── p2study/ p3study/ p3dev/ p3train/ MicroDuck_P3_Sim_R1/
    ├── p4dev/ p5dev/ p6dev/     # P2–P6 迭代（p6dev 为最新，约 16 GB）
    └── *.zip                    # 历史发行/交付压缩包
```

> 复现脚本时，请把 `models/` 视为原工程的根目录（例如在 `models/` 下执行文档中提到的 `python weight_review/...`）。目录内说明的相对链接保持原样有效。

## 版本摘要

| 阶段 | 代表目录 | 内容与结论 |
| --- | --- | --- |
| 开放骨架版 | `models/outputs/`、`models/work/` | 47.6 cm 开放骨架十五轴，STEP/GLB、打印件与静载验证 |
| 紧凑版 47.6 cm | `models/compact/` | 1.80× 官方外形，家用 FDM 分件，整机约 3.33 kg |
| 缩小版 42.3 cm | `models/compact_small/` | 230.3 × 257.2 × 422.9 mm，含平衡/步行 RL 与 20 秒行走回放 |
| 42.3 cm 装配修订 | `models/fit_42/` | 逐项修正上轮 14 处装入问题，给出双髋试装与整机打印包 |
| 平台与减重研究 | `models/platform_compare/`、`weight_review/`、`duck_torque/` 等 | 双足/四足对比、膝关节负担、减重与低负荷步态研究 |
| 结构构型研究 | `models/agile_hardware/`、`function_first/`、`form15/`、`balance15/` | 结构优化、功能优先、Simple15、Balance15 等并行方案 |
| P1–P5 | `models/release15/`、`p2study/`、`p3dev/`、`p4dev/`、`p5dev/` | 从打印装配版到低踝步行、无护架起身实验 |
| P6 / P6I（最新） | `models/p6dev/` | 无护架起身、壳体轻量化、拓扑优化、双膝让位；当前仅建议断电试配 |

逐项结论与限制请以各版本 `README.md` 为准。

## Git LFS 与大型资产

`models/` 中约 23.5 GB 的二进制资产（STL/STEP/3MF/GLB、NPZ/NPY、ZIP、视频、图片、PDF 等）由 **Git LFS** 管理：Git 仓库中保存 LFS 指针，实际文件存储于 Git LFS 对象库。文档、源码与文本型验证数据由普通 Git 跟踪。

- LFS 规则与提交规范见 [.gitattributes](.gitattributes) 与 [docs/GIT_COMMIT.md](docs/GIT_COMMIT.md)。
- 克隆仓库时需先安装 Git LFS：`git lfs install && git clone <仓库地址>`。
- 根级发行包校验值见 [docs/ARCHIVE_SHA256SUMS.txt](docs/ARCHIVE_SHA256SUMS.txt)。

## 许可

- 本制作包整机组合及由 Pollen Robotics 外形派生的模型按 **CC BY-NC-SA 4.0** 提供（署名、非商业、相同方式共享）。
- 上游软件与 MJCF 依 Apache-2.0；飞特样本资料归原发布方。
- 许可原文见 [`models/sources/microduck/LICENSE-MODELS.md`](models/sources/microduck/LICENSE-MODELS.md)、[`models/sources/microduck/LICENSE`](models/sources/microduck/LICENSE) 与 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/)。
