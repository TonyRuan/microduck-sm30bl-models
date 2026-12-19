# 复现 P6C

[返回报告](README.md) · [强化学习环境](rl/README.md) · [逐次结果](data/results.csv)

在解压副本的 P6C 目录中运行。下列命令会更新同名文件。仿真环境为 macOS 和 Python 3.12。校验可先执行 `shasum -a 256 -c SHA256SUMS`。包内有表中 618 次仿真的评估记录与几何记录、额外两个旧版干涉样本的原始记录、全部视频所用姿态轨迹及部分对照轨迹。其余逐毫秒序列可按种子重算。

## 回放与复核

```bash
python -m pip install -r P6/geom/requirements.txt -r video/requirements.txt cma==4.6.0
python report.py
python run.py new nominal --jobs 4
python checks/audit.py out/nominal_new --jobs 4
python run.py old blind --jobs 4
python run.py new blind --jobs 4
python checks/audit.py out/blind_old out/blind_new --jobs 4
python report.py
```

仅运行仿真时安装 P6/simulation/requirements.txt 即可。报告程序逐条读取评估和几何记录，核对现有姿态文件的 SHA256、采样数及相同扰动条件，重算 data/results.json 和 CSV。只重新生成动力学记录时，先补做对应几何检查再统计。全程 18.5 秒，每 1 ms 记录一次。checks/accelerate.py 可选用本机 C++17 编译器生成包围盒筛选库，顺序先执行 `python checks/accelerate.py`，再运行几何检查。未生成时使用原 Python 路径。两种方式均执行 FCL 三角面检测，旧版出现干涉的 back4 已做过两条路径的完整结果比对。

| 命令参数 | 用途 |
|---|---|
| old / new / single | P6R、P6C、关闭重试的 P6C。single 仍保留第一轮主动卸力 |
| nominal | 每个入口一条，合计 8 条 |
| old64 | 上轮 64 个开发样本，含 fb1 和 fl3 |
| fresh / unseen | 本轮两组回归，分别采用 61730319、80206171。前者含自然重试，后者参与了后仰修正边界的调整 |
| stalls | 980055，前跌、俯卧、右倾、右侧卧各 8 次。第 110 个控制周期起保持旧指令 5–7 周期 |
| dropout | 开发用固定条件，不计入报告 |
| wide | 719321，扩展开发组，含防后倒优化样本 |
| range | 820318，扩展压力复测，48 条。晚仰修正的渐变区改动后复跑受影响轨迹。该组用于检查边界 |
| blind | 98240510，最终冻结控制器的独立 64 组新旧对照 |

```bash
python run.py new stalls
python run.py single stalls
python checks/audit.py out/stalls_new out/stalls_single --jobs 4
python run.py new range
python checks/audit.py out/range_new --jobs 4
python run.py new old64 --tags fb1 fl3
python run.py old old64 --tags fb1 fl3
python checks/audit.py out/old64_new/fb1.npz out/old64_new/fl3.npz out/old64_old/fb1.npz out/old64_old/fl3.npz
```

指定 --tags 时只更新单例文件，重建整套汇总需去掉 --tags。fresh_single 只收录触发二次尝试的 fb5、fb7。results.csv 中 both 表示站稳且无额外干涉，pass125 仅看 12.5 秒内，strict 另看原始关节超程与主动速度。统计数组依次为中位数、90 分位和最大值。pairs 按两版均失败、只有新版通过、只有旧版通过、均通过排序。早期汇总 data/prior.csv 沿用旧版计时方式，当前表中的 settle_from_release_s 从释放开始，记录最后一次进入持续稳定区间的时间。head_fall_N 和 head_rise_N 分别从前 2 秒和后 16.5 秒中计算。被动止挡与驱动器分开记录。

## 控制器与动作训练

```bash
python reproduce.py
python check_commands.py
```

第一项需要 C++17 编译器，会生成 train/kernel.so，检查三个短前缀，以及落地、摆腿、收腿、卸力和防后倒参数与保存候选是否相符。第二项按包内所选轨迹复核反馈指令，若要复核全部请先生成相应组的轨迹。不要自行从裸 XML 播放指令，使用 run.py 或 rl/duck_env.py 才能还原三处弹性承力面与转速相关扭矩限制。训练用 C++ 接口仅为加速搜索。正式测试使用 P6/evaluate.py。

- train/landing 记录了初跌缓冲的搜索和候选。train/press 中的 README.txt 说明了双腿和颈部协同优化，train/brake 保存后仰修正搜索及前缀状态。切换分支后需要重新验证完整动作。
- 如要复训翻身，可在完整副本中按顺序执行 sweep.py、evol.py、fine.py。sweep.py 会本地生成缓存 warm.pkl，仅加载自己生成的缓存。evol.py 和 fine.py 均覆盖候选文件。额外的慢翻身分支训练用 extra.py、pickextra.py，依赖早期开发版 wide 轨迹，程序包仅附所选候选与优化记录，重新拟合请先跑自己的 wide 序列并重新筛选。冻结的参数可直接重建。
- resfit.py 做 15 种卸力时长与颈部偏移组合对比。recovery.py 包含交接、反馈、卸力与重试逻辑，brace.py 负责撑起，brake.py 负责防止后仰。第二次仍不能起身时停止继续重试，仍输出站姿目标。无硬件接口。
- data/freeze.txt 记录最终测试的控制器与参数摘要。data/verified_controls.json 为 202 段历史回放的逐控制周期指令对照，最大绝对差小于 3×10⁻¹⁶ rad。训练加速器在少量末段存在微小数值差异，data/replay.json 保留诊断，涉及本报告的 7 段均用 Python 正式动力学复算，控制与位置序列完全一致，见 data/rechecked.json。极小状态差异也可能改变接触仿真，跨平台请重验。

## 重绘视频

```bash
python video/pairs.py rescue
python video/pairs.py impact
python video/nominal.py
python video/nominal.py --limits
```

重绘需要支持 MuJoCo 的图形后端及中文字体。影片从记录的真实时序提取，每秒 25 帧，1 倍播放。并排影片在同一时刻释放，两边分别推进动力学。剪辑省略了部分末尾静止时间，评估均覆盖整段。
