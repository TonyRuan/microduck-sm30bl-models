# 复算视频使用的 P6B

在解压的 P6 根目录运行，使用 Python 3.12。文件名与目录保留原样。大部分脚本会更新对应记录，建议在副本上复算。安装依赖后可用 CPU 运算。模型不提供实机下发接口。

```bash
python -m pip install -r requirements.txt -r geom/requirements.txt -r media/requirements.txt
python probe/validation.py nominal
python probe/audit.py probe/runs/*.npz
python failure.py
python probe/audit.py failed/challenge.npz
python probe/summary.py
python probe/replay.py
python probe/validation.py stress
python probe/validation.py blind
python probe/holdout.py
python probe/walk.py
python probe/audit.py probe/walk.npz
python rl/selftest.py --seat --out rl/seat_test.json
python media/render.py getup
python media/render.py walk
python media/render.py limit
```

视频需要 MuJoCo 的离屏 OpenGL 环境和中文字体，路径在 media/render.py 顶部。命令行 glob 展不开时，逐个把 npz 文件名交给 audit.py。重放比较所有 1 ms 时刻的 22 项广义位置，包括浮动基座。不同数值库、架构和接触求解误差可能放大，原始重放文件也保留在包内。

## 模型与判定

- simulation/seat.xml、seat.mass.json 与 probe/cad 是三处承力面试验模型，probe/commands.npz 与 routes.json 为最终策略。使用 probe/seat.py 的 apparatus 和 support，或 Gymnasium 的 seat=True。只加载 XML 不会自动启用单向接触。仿真以 1 ms 积分，20 ms 更新 15 个目标角，按有符号关节速度限制转矩。迟滞测试延后 1–4 个物理步写入目标。
- 试验保留反向行程约束，三个受压方向的原限位仅在敏感性模型中后移 30°，不表示机械行程扩大。弹性接触取压缩量大于零时 max(0, K×压缩角 + C×压缩角速度)。以实际接触角验算 F02 与两大腿及颈杆的网格压入。未建模屈曲、开裂、摩擦滞回和二次碰撞。原数值限位与真实接触不能重复计力。
- 初始姿态见 core.py。先缓冲 2 秒，观察 10.5 秒起身，续走例为 7 秒起身加 7 秒步态。末 50 个控制周期要求重力方向误差范数 <0.0872，机体高度误差 <12 mm，线速度 <0.06 m/s，角速度 <0.45 rad/s，左右脚末采样分别 >3 N，其他触地合计 <1 N。计时从缓冲末端至最后一次不满足条件的下一周期。getup 指达到此判据且初始落地。within 另要求起身越程不大于 0.01°、主动正功时速度在包络内。两者均未包含强度验收。
- 输出的 stop 是关节止挡的反力矩绝对值，三个方向在 P6B 中记录等效弹性反力。touch 按左足、右足、头颈、躯干、其他分类。速度以 rad/s、坐标以 m、力以 N、扭矩以 N·m 计。电机按位置伺服近似，功率大于 1 mW 才算主动速度。CAD 只比对不同连杆，地面距离单列。报告保留了原始网格交叠和按接触角分类后的统计。

## 实验历史

根目录 evaluate.py 默认跑原 P6 基线，指令在 policies 内，verified 留存其结果。roll 是较早的仰卧翻身训练记录，initial 是未优化落地时的指令，search/land.py 可重新做该阶段搜索。probe/unretuned.json 为换件后尚未重选动作的一次对照。最终动作已保存，不需要先训练。

```bash
python evaluate.py
python cad.py verified/*.npz
python replay.py
python sensitivity.py
python probe/contact.py
python probe/robust.py
```

最后两条仅供接触敏感性研究，需要 macOS 或 Linux、C++17 编译器与 MuJoCo 4.1。先运行 contact.py 编译本机动态库。study.json 用 P6 旧质量测试接触位置，robust.json 使用 P6B 新质量和最终指令。接触时重用未产生承力的前段状态以缩短搜索，预先检测接触角是否被触及。更改模型和编译环境后应重新编译。probe/retune.py、rear.py 和 library.py 为局部重新选轨工具。更换轨迹后必须重做完整回放。在 P6B 超出原窄棱角度后，仿真只能作诊断。

P6B 重建脚本 probe/build.py 从基线和 3 个已切片改件生成质量与 XML。probe/assembly/audit.py 及 frame.py 读取新模型。重新生成装配图另装 guide/requirements.txt。导出 STL 的装配坐标和打印坐标不同，研究目录内只允许 print 和 plates 下的文件送入切片器。校验可在未改动的解压目录运行 `shasum -a 256 -c SHA256SUMS`。
