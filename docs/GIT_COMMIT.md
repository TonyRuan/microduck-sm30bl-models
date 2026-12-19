# Git 提交规范与大型资产策略

## 仓库定位

本仓库把整理后的工作区作为 **文档、源码与文本验证数据** 的版本库；整套约 23 GB 的二进制模型与媒体文件继续保存在工作区 `models/` 下，用于本地制作和归档，不进入普通 Git 对象库。

这样做的原因：

- 直接 `git add` 全部内容会把 14 GB NPZ、3.4 GB STL、3.1 GB ZIP/STEP/3MF/GLB 等写进 `.git`，仓库体积将超过 20 GB，克隆、备份和托管都会变得不可用。
- 上游资料附带 CC BY-NC-SA 4.0 / Apache-2.0 条款，模型资产更适合按发布包或 Git LFS 单独管理，并与校验值对应。

## 跟踪范围

### 进入 Git

- 根目录与 `docs/` 下的全部 Markdown 说明、清单与校验文件
- `models/` 下的文档（MD/TXT）、建模与验证源码（PY/SH/JS/MJS）、配置与验证数据（CSV/JSON/XML/HTML 等文本）
- `.gitignore`、`.gitattributes`

### 不进入 Git（保留在工作区）

在 `.gitignore` 中按扩展名与目录忽略：

- 模型/打印文件：`*.stl`、`*.step`、`*.stp`、`*.3mf`、`*.glb`、`*.gltf`、`*.obj`
- 数组/中间数据：`*.npz`、`*.npy`、`*.pkl`
- 压缩包：`*.zip`、`*.7z`、`*.tar*`
- 媒体：`*.mp4`、`*.mov`、`*.gif`、`*.png`、`*.jpg`、`*.jpeg`、`*.webp`、`*.pdf`
- 编译/缓存/系统文件：`__pycache__/`、`*.pyc`、`*.so`、`*.log`、`.DS_Store`、`.codex-attachments/`

> 说明：上述文件仍完整存在于本地 `models/`，本仓库不会删除它们。`git clean -fdx` 会删除被忽略文件，**切勿在未备份时执行**。

## 需要版本化大文件时

1. **推荐：Git LFS**（需先安装并配置远端）：
   ```bash
   git lfs install
   git lfs track "models/p6dev/p6i/P6I_FDM/**/*.stl"
   git add .gitattributes
   ```
   仅对需要长期版本化的关键发行包启用 LFS，避免把整个 23 GB 工作区放入 LFS。
2. **或使用独立发布归档/对象存储**：在提交说明和 `docs/ARCHIVE_SHA256SUMS.txt` 中记录文件名、版本、SHA-256 与下载位置。
3. 新增大文件后，先运行校验并更新清单：
   ```bash
   shasum -a 256 <archive.zip> >> docs/ARCHIVE_SHA256SUMS.txt
   ```

## 提交信息规范

采用 Conventional Commits 前缀，正文用中文说明「改了什么 / 为什么」：

```text
<type>(<scope>): <简短标题>

- 变更点 1
- 变更点 2
```

常用类型：`docs`（文档/索引）、`feat`（新增模型或脚本）、`fix`（修正说明或脚本）、`chore`（目录/配置/忽略规则）、`refactor`（目录重组）。

示例：

```text
docs(models): 补充 P6I 试配包索引与间隙数据
fix(p6dev): 修正 P6I_Sim 分轴力矩表链接
chore(repo): 更新发行包 SHA-256 清单
```

## 目录与工作流约定

- 原始工程根目录是 `models/`：运行复现脚本时 `cd models`，或把脚本中的相对路径以 `models/` 为根理解。
- 新模型迭代在 `models/` 下新建独立目录，不覆盖旧版本；完成后更新：
  1. `README.md` 当前状态与快速入口
  2. `docs/VERSIONS.md` 版本时间线
  3. `docs/MODELS.md` 资料索引
  4. `docs/INVENTORY.csv`（如顶层新增条目）
  5. `CHANGELOG.md`
- 大文件不进入普通提交；更新文本后执行 `git status` 检查，再按上面的信息规范提交。

## 本次初始化说明

- 原工作区无任何 commit；`.git` 中遗留约 15 GB 的 Codex turn-diff 临时对象（两个悬空 tree ref，不属于提交历史）已清除。
- 原有顶层内容整体移入 `models/`，兄弟目录关系保持不变，因此各 README 与脚本中的相对路径继续有效。
- 本次初始化提交记录见 [COMMIT_LOG.md](COMMIT_LOG.md)。
