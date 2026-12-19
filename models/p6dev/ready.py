from pathlib import Path
import shutil
F=Path('P6B_FDM');R=Path('P6')
def edit(p,items):
 s=p.read_text()
 for a,b in items:s=s.replace(a,b)
 p.write_text(s)
for p in (F/'guide').glob('*.md'):
 edit(p,[('P6','P6B'),('1,116.15','1,116.99'),('1,624.42','1,625.94'),('3,393.09','3,393.94'),('balance.mass.json','seat.mass.json'),('[复核脚本](audit.py)','装配路径复核程序'),('只用本包','[三处承力面](../stop/README.md)已经合入 07、08 盘，两侧大腿和颈前杆应带有一体凸台。仅建议分阶段试配，整套尚未通过动力验收。\n\n只用本包')])
p=F/'guide/README.md';s=p.read_text().split('如果只需照图装配')[0];p.write_text(s+'图中按新版几何装入。复核脚本位于完整研究包的 probe/assembly 目录。\n')
p=F/'neck/README.md';s=p.read_text().split('可在 P6 根目录')[0];p.write_text(s.replace('**只更新右躯壳 body_R。**','**本节为右躯壳 body_R 的局部检查。** P6B 另更新了颈前杆的止挡，见[承力面报告](../stop/README.md)。以下专指未改动的右壳配合区域，保留之前的局部数据。'))
edit(F/'battery/README.md',[('[复核脚本](check.py)','完整研究包内的后托复核脚本'),('返回 P6 总览','返回 P6B 总览')])
for p in [F/'stop/README.md',R/'probe/report/README.md']:
 edit(p,[('P6 机械止挡试件','P6B 机械止挡试件'),('原整盘文件没有包含这些新增几何，应直接对试件重新切片。','本次的 P6B 试制包已将改件编入第 07、08 盘。原 P6 研究基线的同号盘没有这些改动。'),('cad 目录是装配坐标。','研究包中的 cad 目录是装配坐标。')])
p=F/'stop/README.md';p.write_text(p.read_text().split('## 复现')[0]+'复算程序在 P6 研究包的 probe/report/src 目录中。\n')
shutil.move(F/'stop/src','legacy/stop_src')
p=R/'guide/README.md';s=p.read_text().replace('**先打量规','**此页归档 P6 基线。视频和本轮试制件为 P6B，双髋与颈根试制请用独立 P6B_FDM 包的同名手册。**\n\n**先打量规');p.write_text(s)
p=R/'rl/README.md';s=p.read_text().replace('## 如何使用','''## 使用视频中的 P6B

加上 `seat=True` 选择二次调过的动作与三处承力面的弹性模型。默认 `seat=False` 保留原始 P6 数值限位基线。两者的 15 轴动作顺序相同，指令库与惯量不同，不要混用。仅加载 seat.xml 会沿用数值限位，必须使用环境或 probe/seat.py 中的单向接触模型。超过旧窄棱接触阈值会终止环境并扣分。实际接触刚度和撞击响应仍需标定。

```bash
python selftest.py --seat --out seat_test.json
python train.py --task getup --randomize --seat
```

[新版自测](seat_test.json) 与 [PPO 接口日志](seat_ppo.txt) 均已运行。零残差验证保持原库指令，随机扰动表现见[整体验证](../README.md)。学习到的残差需要重新执行运动和几何审查。

## 如何使用''').replace('DuckEnv(task="getup", reference=True, randomize=False)','DuckEnv(task="getup", reference=True, randomize=False, seat=True)');p.write_text(s)
