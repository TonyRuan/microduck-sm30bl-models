# P6R 复现与继续训练

[回到起身报告](README.md) · [强化学习接口](rl/README.md) · [每次测试数据](data/results.csv)

解压后可直接用浏览器打开 index.html。包内含所有视频、模型、每段测试记录和轨迹，不含控制实物的程序。建议在解压副本中运行，脚本会改写同名结果。校验原始内容时，在 P6R 目录先运行 `shasum -a 256 -c SHA256SUMS`。

## 仿真与几何复核

以下从 P6R 目录启动，开发环境为 macOS、Python 3.12。请在独立虚拟环境中安装。仅使用仿真可只安装 P6/simulation/requirements.txt。模型包含三个单向承力面和速度相关的扭矩限制，需要通过运行脚本或 Gymnasium 环境加载。

```bash
python -m pip install -r P6/geom/requirements.txt -r video/requirements.txt cma==4.6.0
python run.py new nominal
python run.py old paired
python run.py new paired
python checks/audit.py out/nominal_new out/paired_old out/paired_new --jobs 4
python report.py
```

分别在对应目录写入轨迹、单次 JSON 与几何结果。标准测试记录完整状态，扰动测试只保留每毫秒的姿态序列和评估指标。report.py 校验轨迹与几何结果对应的 SHA256，汇总到 data/results.csv 和 data/results.json。stand 为站稳，clean 为全程未发现额外三角面相交或二次接触风险，both 为同时满足，strict 为 P6 的原始越程和速度联合判据。统计数组的顺序为中位数、90 分位和最大值。

```bash
python run.py new prior
python compliance.py
python video/render.py getup
python video/compare.py fr0 back5 ff0
```

prior 复核旧 40 组，compliance 单独改变承力面刚度，两者均未纳入主几何统计。重绘视频需要可用的 MuJoCo 图形后端和中文字体。对比视频可把参数换为其他成对测试的样本编号。

## 训练记录

仿真回放直接读取 data/control.npz，无需编译。若要从保存的候选重建动作，请在本机使用支持 C++17 的 c++ 编译器及匹配的 MuJoCo 版本。

```bash
cd train
python engine.py
python reproduce.py
```

第一步在本地生成 kernel.so 并做三段短轨迹对比。第二步从检查点重建全部 11 组指令数组，逐项与交付数据对比。没有将本机的动态库打入压缩包。训练加速器使用 MuJoCo 本地接口，升级版本后需要重新编译和对照验证。

继续优化可在单独副本的 train 目录依次运行下列程序。它们会覆盖候选记录。仰卧五组动作与右侧落地修正分别从 roll/profiles.npy 和 side/trim.npz 起步。旧版 stress、blind、holdout 均作为开发集。请另换随机种子验收后续版本。

```bash
python momentum.py
python finishroll.py
python settle.py
python soften.py
```

四步依次优化摆腿起转、翻到俯卧、起身站稳、落地缓冲。turnout.py、assemble.py 和 reproduce.py 中记录了本次选用的候选序号。重新搜索后要按表现重选，不应默认沿用旧序号。可用 `from reproduce import actions` 取回合成结果，写入副本的 data/control.npz 后重新启动进程复测。history 目录保存本轮搜索输出。PPO 独立接口见 [强化学习说明](rl/README.md)。
