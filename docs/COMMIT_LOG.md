# 提交记录（COMMIT_LOG）

分支：`main`　|　整理日期：2026-12-20　|　跟踪文件：18,444 个（原始内容约 512.9 MB，仓库对象压缩后约 71 MB）
远程仓库：`origin` → <https://github.com/TonyRuan/microduck-sm30bl-models>（私有）

| 顺序 | 提交哈希 | 提交信息 | 主要内容 |
| ---: | --- | --- | --- |
| 1 | `78e005a1` | `chore(repo): 配置忽略规则与文本属性` | `.gitignore`、`.gitattributes`：忽略约 23 GB 大体积二进制/媒体/压缩包/缓存，统一文本换行 |
| 2 | `5b18f361` | `docs(repo): 重写总入口并补充版本目录与清单` | 根 `README.md`、`CHANGELOG.md`、`docs/VERSIONS.md`、`docs/MODELS.md`、`docs/GIT_COMMIT.md`、`docs/INVENTORY.csv`、`docs/ARCHIVE_SHA256SUMS.txt` |
| 3 | `dbc11a8f` | `docs(models): 归档各版本说明、验证报告与数据` | `models/` 下 15,321 个文档与文本数据文件（Markdown/TXT/CSV/JSON/XML/HTML 等） |
| 4 | `6d42d11e` | `feat(models): 归档建模与验证源码` | `models/` 下剩余 3,114 个源码/脚本文件（Python、Shell、JavaScript、C/C++ 等） |
| 5 | `0bd0a47` | `docs(repo): 记录提交日志` | 新增本文件；后续页面通过 `git log` 查看完整历史 |
| 6 | 本提交 | `docs(repo): 补充 GitHub 仓库地址` | README 增加仓库链接；提交日志补充第 5、6 条记录 |

## 说明

- 仓库无更早提交；原工作区 `.git` 中遗留的 15 GB Codex 临时 checkpoint 物体（无 commit/ref 历史）已清理后再初始化。
- 大型模型与媒体文件保留在本地 `models/`，不进入以上提交；排除规则和后续纳入方式见 [GIT_COMMIT.md](GIT_COMMIT.md)。
- 查看完整历史：

```bash
git log --stat --oneline
git show --stat <commit>
```
