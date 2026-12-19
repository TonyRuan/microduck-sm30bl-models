# MicroDuck P6F · 六件拓扑优化外壳 · 仿真与检查

**仿真用，禁止直接发送至实机。** [计算、装配与限制](review.md) · [统计](data/results.json) · [120 组记录](data/results.csv) · [Gymnasium 自检](rl/selftest.json) · [质量与对位](data/change.json)

[旧孔对照图](overlay.png) · [六件密度演化](density.html) · [SIMP 数据与代码](study/README.md)

优先用 [seat.xml](P6/simulation/seat.xml) 和 [运行入口](run.py)，保留 P6B 的三处弹性承力面。加载器和止挡程序见 P6/probe/seat.py。单独加载 XML 不能代替控制器及止挡逻辑。balance.xml 是另一套无新版承力面的对照配置。仿真资产为装配坐标，勿作为打印输入。电池名义质量 235 g。

复用原参考动作与闭环自救。重新计算两套机型的显示网格、质量、转动惯量和站姿预载，重新建立 seat 的相邻连杆检查区间。原接触代理保持不变。标准、常规和扩展三组各自复用之前的测试序列。附带全部评估和几何日志，下载包仅保留标准八姿势的逐毫秒轨迹。可按下列命令在副本中重新生成，复算会覆盖同名文件。原 P6C 程序和数据没有改动。

## 运行

使用 Python 3.12 和包内依赖版本。动力学及 Gymnasium 用仿真依赖，CAD 复核另需 geom 依赖，可分两个环境。加速库可选，编译失败可直接使用默认 Python 路径。

```sh
python -m pip install -r P6/geom/requirements.txt
python checks/accelerate.py
for s in nominal blind range
do
  python run.py new "$s" --jobs 4
  python checks/audit.py "out/${s}_new" --jobs 4
done
python report.py
python rl/selftest.py --jobs 3 --out rl/selftest.json
```

[Gymnasium 环境](rl/duck_env.py)的参考模式已回放八种起身和 8 秒行走，行走前进约 0.400 m。直接动作和残差接口已做基础检查。可选训练脚本 rl/train.py 另需安装 stable-baselines3 和 torch。本次未训练新的神经网络。

[结构筛查记录](study/README.md)含几何生成和相对刚度计算代码，作为原项目的补充，仿真本身不依赖它们。基于 Pollen Robotics MicroDuck，见[上游许可](P6/licenses/UPSTREAM_MODELS.md)。
