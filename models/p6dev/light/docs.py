from pathlib import Path
import json,shutil,hashlib,math,csv
from markdown_it import MarkdownIt
H=Path(__file__).resolve().parent;D=H.parent
K=D/'P6D_FDM'; T=D/'P6D_Skins'; R=D/'P6D_Sim'
def cp(a,b):
 b.parent.mkdir(exist_ok=True,parents=True);shutil.copyfile(a,b)
def read(a):return json.loads(a.read_text())
def sha(a):return hashlib.sha256(a.read_bytes()).hexdigest()
def save(a,d):a.write_text(json.dumps(d,ensure_ascii=False,indent=2)+'\n')
def rows(a):return list(csv.reader(a.open(encoding='utf-8-sig')))
def csvout(a,z):
 with a.open('w',encoding='utf-8-sig',newline='') as f:csv.writer(f).writerows(z)
for name in ['overview.png','compare.html']:cp(T/name,K/name)
change=read(K/'checks/change.json')
for p in ['change.json','neck_inertia.json']:cp(K/'checks'/p,T/'checks'/p)
for p in (K/'checks').glob('contact*.json'):cp(p,R/'data'/p.name)
for p in ['change.json','neck_inertia.json']:cp(K/'checks'/p,R/'data'/p)
for p in (H/'assembly').glob('*'):
 if p.name.startswith('step_') or p.name in ('paths.json','audit.log','render.log','合拢检查.csv','hits.json'):cp(p,K/'guide'/p.name)
z=read(H/'assembly/assembly_check.json')
for k in z['sha256']:z['sha256'][k]=sha(R/'P6/simulation'/k)
a=rows(K/'guide/合拢检查.csv')[1:];assert len(a)==37 and sum(int(w[-2])for w in a)==44830 and sum(int(w[-1])for w in a)==0
assert len(list((K/'guide').glob('step_*.png')))==37
save(K/'guide/assembly_check.json',z);save(R/'data/assembly_check.json',z)
a=rows(K/'guide/实称记录.csv');q=read(K/'checks/manufacturing.json')['parts']
for w in a:
 if w[0]in q:w[2]=str(round(q[w[0]]['net'],3))
 if w[0]=='主机总重':w[2]='3372.213'
csvout(K/'guide/实称记录.csv',a)
print('record mass',sum(float(w[2])for w in a[1:-1]))
notice='''**先断电试配。** 原版和开窗版都存在后托下沉时绑带碰腰梁的可能。先装后托，用惰性配重模拟电池 235 g、电控 100 g 和绑带软垫 10 g，装载合计约 345 g，已装的绑带和软垫计入该数。观察托架下沉、夹带、髋部间隙和插头走线。如有夹压、卡滞或明显变形就停止。暂不建议整机批打、带电翻滚或实机跌落。'''
for name in ['battery/README','guide/README','guide/shell','guide/hips','guide/module','guide/pictures','neck/README']:
 p=K/(name+'.md');s=(D/'P6B_FDM'/(name+'.md')).read_text()
 if name!='neck/README':s=s.replace('P6B','P6D')
 s=s.replace('1,116.99','1,095.26').replace('1,625.94','1,621.97').replace('3,393.94','3,372.21').replace('28.345 g','25.522 g').replace('38.44 g','40.30 g').replace('在 P6 包内','在 P6D 包内').replace('复核脚本位于完整研究包的 probe/assembly 目录。','复核结果见[路径记录](assembly_check.json)。')
 if name in ('battery/README','guide/shell','guide/README'):s=s.replace('\n\n','\n\n'+notice+'\n\n',1)
 if name=='guide/shell':s=s.replace('## 合壳前','## 合壳前\n\n核对[开窗对比](../compare.html)。确保窗棱没有支撑残留或裂纹，内部线束不能越过孔缘或进入活动下喙、颈轴和髋部的运动范围。')
 if name=='neck/README':s=s.replace('\n\n','\n\nP6D 沿用了右壳原有避让槽。下方独立净距记录为 P6B 局部检查，当前打印参数和重量已更新。\n\n',1)
 p.write_text(s)
base='''# MicroDuck P6D · SM30BL 外壳试装版

'''+notice+'''

[拖动比较原版与开窗版](compare.html) · [单件打印参数](打印件清单.csv) · [分盘清单](分盘清单.csv) · [计算与风险](review.md)

![整机和开窗效果](overview.png)

## 相对 P6B 的改动

| 打印件 | 新窗数 | 原净重 g | 本版 g | 重点保留 |
|---|---:|---:|---:|---|
| [左头壳](print/head_L.stl) | 7 | 52.98 | 49.01 | 上喙、接地弧面和嘴部驱动座 |
| [右头壳](print/head_R.stl) | 7 | 58.93 | 54.19 | 接地外缘和头部横滚轴安装面 |
| [前面板](print/face.stl) | 5 | 18.03 | 13.84 | 四个螺孔、圆环和原孔位 |
| [下喙](print/lower_bill.stl) | 3 | 34.84 | 31.67 | 夹持沿、双横筋和轴耳 |
| [左躯壳](print/body_L.stl) | 5 | 28.68 | 25.84 | 电池托耳、固定座、附件连接区 |
| [右躯壳](print/body_R.stl) | 5 | 28.35 | 25.52 | 后托安装区和颈部插头让位槽 |
| 合计 | 32 | 221.80 | 200.08 | 按未四舍五入值汇总 |

保留 15 个关节、颈部全套构件、原紧固件与外形包络，无护架。新增开口可露出内部机构，线束应收在壳内并避开运动范围。下喙底部三窗会漏小物件。若需要用喙兜小物，可沿用原版下喙，届时整机重量和起身数据须重验。轴承盖、四肢、髋桥、腰梁、头部内架、颈杆和后托承担定位或载荷，均沿用 P6B。

'''
printset='''## 打印设置

按毫米、100%、原摆向、按层打印。3MF 只存几何和摆放，需手动设置机器、材料与切片参数。STL 和 3MF 二选一。基准为可用 220 × 220 mm 热床、PETG、0.4 mm 喷嘴与线宽、0.20 mm 层高、网格填充。实际先检查支撑、首层、外沿和热床禁印区。

| 内容 | 墙数 | 顶底各层 | 填充 | 支撑 |
|---|---:|---:|---:|---|
| 前面板 | 4 | 4 | 25% | 关闭 |
| 左右躯壳 | 3 | 4 | 15% | 全域 50°，10 圈 Brim |
| 下喙及左右头壳 | 2 | 3 | 12% | 全域 50°，10 圈 Brim |

头壳首层实际截面变小，保留外沿。拆支撑时托住窄边，别扭撬上喙和安装耳。试合先确认嵌件和螺丝不顶底，按 20° 开喙合头壳，再回到闭合零位，检查全程走线和干涉。不要强扳舵机。

基于 Pollen Robotics [MicroDuck](https://github.com/pollen-robotics/microduck_rl) 改制，模型沿用[上游许可](licenses/UPSTREAM_MODELS.md)。改动包括 SM30BL 单边轴支承、关节与后托结构和本次六件开窗。
'''
(T/'README.md').write_text(base+'''## 只换外壳

本包只有 6 件，可替换 P6B 同名件。**这 5 盘各打印一次，共约 345.84 g 耗材，已含支撑和外沿。** 如果改用整机包，整机的 02 盘还含双脚掌，别重复打印面板。六件以外的装配顺序和五金使用整机手册。

[02 单独面板](plates/02_face.3mf) · [09 左右躯壳](plates/09_body.3mf) · [10 下喙](plates/10_bill.3mf) · [11 左头壳](plates/11_head_L.3mf) · [12 右头壳](plates/12_head_R.3mf)

'''+printset)
(K/'README.md').write_text(base+'''## 整机分阶段试装

先按[装配手册](guide/README.md)试量规、单轴与左踝。分别验证[双髋](hips/README.md)、[颈根](neck/README.md)、[止挡](stop/README.md)和[后托](battery/README.md)。新壳体见[装配图](guide/pictures.md)及[合壳步骤](guide/shell.md)。实称后填入[质量记录](guide/实称记录.csv)，仿真数据需按实物更新。

本套 13 个分盘文件共打印 15 次，05 盘三次。整机 83 个装机打印件预计净重 1,095.26 g，量规和支撑计入后整套约 1,621.97 g，空样另计。与 P6B 比，装机净料减少 21.72 g，整套耗材只减少约 3.97 g，开窗增加了部分支撑。改动的盘是 02、09、10、11 和 12。02 含双脚掌与新面板，已打的脚掌请从该盘移除。其余盘保留原件。

![分盘设置](分盘图.png)

'''+printset)
review='''# P6D 开窗、试装和仿真复核

[返回总览](README.md)

本次以固定外形和接口下的净重最小化为目标。比较圆角开窗的有无、大小和位置，并在候选间检查刚度、装配和接地。材料仅在选定区域移除，没有做整机连续密度全局寻优。重量是同一 CuraEngine 基准下的逐件估计，材料密度取 1.27 g/cm³，**未做实物测量**。

## 哪些孔被保留下来

| 对象 | 选择方法 | 边界与限制 |
|---|---|---|
| 左右头壳 | 先保护原来 8 条标准轨迹的近地位置。根据两档体素模型的应变能，在左 140、右 183 个单孔选项中用整数规划选组合，再直接重算组合刚度 | 单独固定每半壳的四个安装座，喙边、前额、前角、前侧、后侧和顶部六片区域分别加载。1.0 和 0.8 mm 网格，最低相对刚度约 85.2%。原轨迹中 799 个近地顶点均保留。首层截面比原件小 |
| 面板 | 81 种筋宽、外围厚度和连接方向组合，保留凸台和前脸特征 | 四孔约束，圆环中央和顶边两个位置分别沿平面两个方向加载。0.68 mm 细网格下最低面内刚度约 54%。未评估面外冲击，不要按压面板提机器 |
| 左右躯壳 | 按应变能分布布置圆角窗，筛掉能从新增窗口正对电池的较大方案 | 两档网格合计 15 种独立工况，后托和附件耳载荷下最低相对刚度约 97.3%。只检查了开窗轴向遮挡，斜向异物和软线仍可进入 |
| 下喙 | 从 18 个肋和开窗组合中选三处 R7 窗。左右 23 × 26 mm，中间 23 × 24 mm | 前缘中间与两侧加载，三档体素模型最低竖向刚度约 95%，前后向约 80%。向前推压和兜小物能力有取舍 |

这些数值均相对各自原件，简化模型只用于方案排序。体素模型按均匀各向同性实心材料，面板按平面应力近似。未建模层间结合、局部缺陷、实际填充、疲劳、螺钉预紧、接触滑移或开孔边缘的动态破坏。粗于薄壁的头壳网格出现数值断层，未用来评定最终刚度。百分数不能换算成可承受的跌落高度。

## 实际减轻了什么

- 六件从 221.80 g 到 200.08 g，降低 9.79%。其中头壳、面板、下喙合计减 16.06 g。整机以 235 g 电池估算，从 3,393.94 g 到 3,372.21 g，降低约 0.64%。[质量和对位](checks/change.json)中的 outside_old_mm3 为布尔运算有符号残差，绝对值小于 0.05 mm³，受 STL 浮点舍入影响。
- 在站立关键帧、其余关节角度固定时，颈根俯仰轴的等效惯量约降 2.26%。重心也发生变化，站立颈根重力矩绝对值由 0.252 小幅升至 0.255 N·m。按同一组起身姿态每 20 ms 复算，6,600 个采样的重力项差值绝对值最大约 0.0255 N·m。未据此推算舵机峰值裕量。[计算数据](checks/neck_inertia.json)
- 全部六件均为单体封闭网格，外包、打印方向及装配基准保留。37 段装配路径共 44,830 个采样姿态未检出移动组与固定组可视三角面相交。检查不涉及终点贴合、同组零件、额外螺钉、工具及软线。3MF 逐件比对了原 STL 的三角面和摆位，变更件及对应整盘均重新切片，未发现缺层或越过基准热床的路径。

## 电池托架

原版和本版的简化自由下挠计算在 1.1 与 1.2 mm 网格下都出现约 3–4.5 mm 的估计值。两版差值约 0.01 mm，远小于网格间差异。原 9 mm 宽绑带可能在自由下挠前触碰腰梁，一旦接触，计算假设就不再成立。该结果提示要核对实物间隙，不能当作实际下沉量。未改绑带规格和电池支架。'''+'\n\n'+notice+'''

## 用新模型复跑闭环起身

使用 P6C 原反馈控制器，并更新打印网格、分件质量、重心、惯量和站姿预载。沿用原碰撞代理和止挡，未收缩碰撞体。以下均复用已有场景和种子做回归，没有重新训练策略。每组连续 18.5 秒，前 2 秒为落地，后 16.5 秒为起身与保持。判定要求最后 1 秒持续站立、双脚承重，并且每 1 ms 的 CAD 复核无额外跨连杆相交或二次止挡风险。

| 场景 | 仅站稳 | 站稳且几何通过 | 原 P6C 同口径 | 本版起身头颈力最高 |
|---|---:|---:|---:|---:|
| 八种标准姿势 | 8/8 | 8/8 | 8/8 | 69.2 N |
| 常规扰动 | 64/64 | 64/64 | 64/64 | 120.1 N |
| 扩展压力 | 42/48 | 39/48 | 38/48 | 302.0 N |

标准姿势包括前跌、后跌、左右倾倒、俯卧、仰卧和两侧卧。常规组电池 230–240 g，摩擦系数 0.66–0.84，力矩比例 95%–100%，延迟 1–4 ms。扩展组电池 200–300 g，摩擦系数 0.55–0.90，力矩比例 90%–100%，延迟 0–7 ms。

所有 120 组轨迹上另比较原壳和新壳的最低点，未见明显支点丢失。新切边顶点最接近地面约 0.73 mm。这个数包含代理模型压入的影响，不能作为可用制造公差。刚体模型无法模拟窗边弯曲或卡住地面凸起。

常规组起身阶段头颈法向接触力的 90 分位由 100.3 降至 97.8 N，最坏值由 107.8 增至 120.1 N。扩展组最坏值由 221.7 增至 302.0 N，发生在 right1，未站稳。力值按 5 ms 滑动平均取峰，指头颈相关刚体的合计接触力。扩展组 6 次未站稳、7 次几何复核失败，二者有重叠。故障涉及后托与左踝插头、左髋附近和头部内支架等。首次相交后的力值只供诊断。原始关节行程和主动速度联合判据仍未通过。不能将仿真动作直接下发到实机。
'''
for folder in (T,K):(folder/'review.md').write_text(review)
(R/'README.md').write_text('''# MicroDuck P6D · 轻量外壳仿真与检查

**仿真用，禁止直接发送至实机。** [计算、装配与限制](review.md) · [统计](data/results.json) · [120 组记录](data/results.csv) · [Gymnasium 自检](rl/selftest.json) · [质量与对位](data/change.json)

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

[Gymnasium 环境](rl/duck_env.py)的参考模式已回放八种起身和 8 秒行走，行走前进约 0.397 m。直接动作和残差接口已做基础检查。可选训练脚本 rl/train.py 另需安装 stable-baselines3 和 torch。本次未训练新的神经网络。

[结构筛查记录](study/README.md)含几何生成和相对刚度计算代码，作为原项目的补充，仿真本身不依赖它们。基于 Pollen Robotics MicroDuck，见[上游许可](P6/licenses/UPSTREAM_MODELS.md)。
''')
(R/'review.md').write_text(review.replace('checks/','data/'))
study=R/'study'
paths='head/build.py head/optimize.py head/strain.py head/verify.py head/energy_1.0_0.8_5.0/*.json struct/mounts.json struct/screen.py struct/spd.cpp struct/*_0.8.json struct/*_1.0.json body/*.json body/*.md body/near.log body/*.py face/design.py face/screen.json bill/*.py bill/*.md bill/comparison.csv bill/ground.json bill/small.json bill/stiffness_small*.json sim/*.py assembly/audit.py assembly/frame.py assembly/paths.json work/slice.mjs'
for pat in paths.split():
 for f in H.glob(pat):cp(f,study/f.relative_to(H))
(study/'README.md').write_text('''# P6D 结构筛查资料

[仿真包说明](../README.md) · [载荷和局限](../review.md)

这里保存了研究脚本与原始筛查记录。脚本按原工程的 p6dev/light 相对结构工作。如需运行几何脚本，将这里的内容复制到原工作区的 p6dev/light 副本，保留原始 P6B_FDM、P6C、head_review 及其他目录。仿真包中的运行、测试和复核不需要原工程。几何计算环境还用到 Shapely、Pillow 和 NumPy，切片基于本地 CuraEngine WASM 和 Cura 定义文件，未在此重复分发。

- head/energy_1.0_0.8_5.0 中的两个 head_*.json 是所选窗口，geometry 文件记录保护区间距和 STL 哈希，metrics 是两档复核数据。用 head/build.py 从窗口重建几何。头部先用 struct/screen.py 的 base L 1.0 等参数生成原壳应变场，head/optimize.py 的 solve 函数接受 meshes=(1.0,0.8) 和 limits=(5.,)。spd.cpp 在 macOS 下可用 c++ -std=c++17 -fPIC -shared spd.cpp -o spd.so -framework Accelerate 编译。默认无加速时使用 SciPy。v1 数据用于对照已淘汰的较大开窗。
- [面板筛选](face/screen.json)保留 81 个组合，selected 记录最终参数和细网格刚度比值。设计程序为 face/design.py。
- [下喙](bill/README.md)与[躯壳](body/README.md)各附备选、试配和筛查数据。文中样件与中间几何由对应脚本在源工作区生成。6 mm 绑带仅为惰性试配备选，未改动正式绑带。
- sim/sync.py 在原工程内先用 CAD 环境传入 geom 生成装配网格和变更记录，再用 MuJoCo 环境运行以更新惯量与预载。envelope.py 复查窗口顶点离地，dynamics.py 比较等效惯量。assembly 中的路径按原工程位置执行，分步图另需 MuJoCo 图形后端和中文字体。
''')
style='''*{box-sizing:border-box}body{font:16px/1.8 system-ui,-apple-system,"PingFang SC",sans-serif;max-width:1060px;margin:0 auto;padding:30px 4vw 60px;color:#173538;background:#fbfcf9}h1,h2,h3{line-height:1.36;color:#073f40}h1{font-size:clamp(25px,4vw,36px);border-top:5px solid #006b62;padding-top:18px}h2{margin-top:36px}p{margin:14px 0}a{color:#007267;text-underline-offset:.17em}img{max-width:100%;height:auto;border-radius:9px}table{border-collapse:collapse;display:block;overflow:auto;max-width:100%;font-size:15px}th,td{border:1px solid #d0dfd9;padding:.52em .8em}th{color:#fff;background:#104949;text-align:left}tr:nth-child(even){background:#edf3f1}pre{padding:1em;background:#edf3f1;overflow:auto}h1+p strong{color:#ad4618}code{overflow-wrap:anywhere}'''
md=MarkdownIt('commonmark').enable('table')
import re
for folder in (K,T,R):
 for f in folder.rglob('*.md'):
  if 'licenses' in f.parts:continue
  h=md.render(f.read_text())
  def link(match):
   name=match.group(1)
   if '://' in name or 'licenses/' in name:return match[0]
   return 'href="'+name.replace('README.md','index.html').replace('.md','.html')+'"'
  h=re.sub(r'href="([^"]+\.md)"',link,h)
  dest=f.with_name('index.html' if f.name=='README.md' else f.stem+'.html')
  dest.write_text('<!doctype html><html lang="zh-Hans"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>'+f.read_text().splitlines()[0].lstrip('# ')+'</title><style>'+style+'</style><body>'+h+'</body></html>')
