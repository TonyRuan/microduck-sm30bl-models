# Git 提交规范与 Git LFS 资产策略

## 仓库定位

本仓库保存 MicroDuck（SM30BL 十五轴改版）的完整迭代资料：

- **文档、源码、配置与文本验证数据**：由普通 Git 跟踪。
- **模型与媒体二进制资产**（约 23.5 GB：STL/STEP/3MF/GLB、NPZ/NPY、ZIP、视频、图片、PDF 等）：由 **Git LFS** 跟踪，Git 中只保存指针文件，实际内容存储在 Git LFS 对象库。

远程仓库：<https://github.com/TonyRuan/microduck-sm30bl-models>（公开）

## 克隆与拉取

首次使用需安装 Git LFS 并启用过滤器：

```bash
brew install git-lfs        # 或对应平台的安装方式
git lfs install
git clone https://github.com/TonyRuan/microduck-sm30bl-models.git
```

只拉取指针、不下载大文件：

```bash
GIT_LFS_SKIP_SMUDGE=1 git clone <仓库地址>
```

## 跟踪范围

### 普通 Git

- 根目录与 `docs/` 下的 Markdown 说明、清单与校验文件
- `models/` 下的文档（MD/TXT）、建模与验证源码（PY/SH/JS/MJS 等）、配置与文本数据（CSV/JSON/XML/HTML 等）
- `.gitignore`、`.gitattributes`

### Git LFS（规则见根目录 `.gitattributes`）

- 模型/打印：`*.stl`、`*.step`、`*.stp`、`*.3mf`、`*.glb`、`*.gltf`、`*.obj`、`*.fbx`、`*.blend`
- 数值/中间数据：`*.npz`、`*.npy`、`*.pkl`、`*.pickle`
- 压缩包：`*.zip`、`*.7z`、`*.tar`、`*.tar.gz`、`*.tgz`、`*.rar`
- 媒体与文档：`*.mp4`、`*.mov`、`*.avi`、`*.mkv`、`*.gif`、`*.png`、`*.jpg`、`*.jpeg`、`*.webp`、`*.bmp`、`*.pdf`

### 仍在 `.gitignore` 中排除（可再生/本地文件）

`.DS_Store`、`.codex-attachments/`、`__pycache__/`、`*.pyc`、`*.log`、`*.so`、`*.dylib`、本地虚拟环境与编辑器配置。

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
feat(models): 增加 P6I 小腿替换件 STL
chore(repo): 更新 Git LFS 跟踪规则
```

## Git LFS 日常操作

```bash
# 查看已跟踪的 LFS 模式
git lfs track

# 查看当前指针文件对应的 LFS 对象
git lfs ls-files

# 拉取缺失的 LFS 对象
git lfs pull

# 新增一类大文件时（自动写入 .gitattributes）
git lfs track "*.stl"
git add .gitattributes
```

- 新增/替换大文件后按常规 `git add`、`git commit`、`git push` 即可，Git LFS clean 过滤器会自动把对象写入 `.git/lfs/objects` 并生成指针。
- 注意 GitHub LFS 的存储/带宽配额：仓库当前约 23.5 GB LFS 对象，若超出账户配额需购买 data pack 或改用独立发布归档。
- 根级发行包 SHA-256 记录在 `docs/ARCHIVE_SHA256SUMS.txt`。
- Git LFS 禁用 `git lfs migrate` 之外的深历史改写；本仓库大文件均在独立 LFS 提交中。

## 目录与工作流约定

- 原始工程根目录是 `models/`：运行复现脚本时 `cd models`，或把脚本中的相对路径以 `models/` 为根理解。
- 新模型迭代在 `models/` 下新建独立目录，不覆盖旧版本；完成后更新：
  1. `README.md` 当前状态与快速入口
  2. `docs/VERSIONS.md` 版本时间线
  3. `docs/MODELS.md` 资料索引
  4. `docs/INVENTORY.csv`（如顶层新增条目）
  5. `CHANGELOG.md`
- 提交前用 `git status` 检查；大文件确认由 LFS 处理（`git lfs ls-files`），不要提交 `.git/lfs/` 目录或本地缓存。

## 初始化与 LFS 迁移记录

- 原工作区无 commit；`.git` 中约 15 GB 的 Codex turn-diff 临时对象已清除。
- 2026-12-20：整理目录并建立首个提交历史；随后将约 23.5 GB 二进制资产纳入 Git LFS。
- 实际提交记录见 [COMMIT_LOG.md](COMMIT_LOG.md)。
