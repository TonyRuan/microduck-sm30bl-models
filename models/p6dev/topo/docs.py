from pathlib import Path
import json,shutil,hashlib,math,csv
from markdown_it import MarkdownIt
H=Path(__file__).resolve().parent;D=H.parent
import sys
ver=sys.argv[1];assert ver in ('E','F')
F=ver=='F';label='P6'+ver
A=(H/'strong') if F else D
W=(H/'strong') if F else H
K=A/(label+'_FDM');T=A/(label+'_Skins');R=A/(label+'_Sim')
man=json.loads((K/'checks/manufacturing.json').read_text())
net=man['net_solo_g'];total=man['filament_with_gauges_g'];weight=sum(k['mass_g']for k in json.loads((K/'simulation/seat.mass.json').read_text()))

def cp(a,b):
 b.parent.mkdir(exist_ok=True,parents=True);shutil.copyfile(a,b)
def read(a):return json.loads(a.read_text())
def sha(a):return hashlib.sha256(a.read_bytes()).hexdigest()
def save(a,d):a.write_text(json.dumps(d,ensure_ascii=False,indent=2)+'\n')
def rows(a):return list(csv.reader(a.open(encoding='utf-8-sig')))
def csvout(a,z):
 with a.open('w',encoding='utf-8-sig',newline='') as f:csv.writer(f).writerows(z)
for name in ['overview.png','density.html']:cp(T/name,K/name)
change=read(K/'checks/change.json')
for p in ['change.json','neck_inertia.json']:cp(K/'checks'/p,T/'checks'/p)
for p in (K/'checks').glob('contact*.json'):cp(p,R/'data'/p.name)
for p in ['change.json','neck_inertia.json']:cp(K/'checks'/p,R/'data'/p)
for p in (W/'assembly').glob('*'):
 if p.name.startswith('step_') or p.name in ('paths.json','audit.log','render.log','合拢检查.csv','hits.json'):cp(p,K/'guide'/p.name)
z=read(H/'assembly/assembly_check.json')
for k in z['sha256']:z['sha256'][k]=sha(R/'P6/simulation'/k)
a=rows(K/'guide/合拢检查.csv')[1:];assert len(a)==37 and sum(int(w[-2])for w in a)==44830 and sum(int(w[-1])for w in a)==0
assert len(list((K/'guide').glob('step_*.png')))==37
save(K/'guide/assembly_check.json',z);save(R/'data/assembly_check.json',z)
a=rows(K/'guide/实称记录.csv');q=read(K/'checks/manufacturing.json')['parts']
for w in a:
 if w[0]in q:w[2]=str(round(q[w[0]]['net'],3))
 if w[0]=='主机总重':w[2]=f'{weight:.3f}'
csvout(K/'guide/实称记录.csv',a)
print('record mass',sum(float(w[2])for w in a[1:-1]))
notice='''**先断电试配。** 原版和开窗版都存在后托下沉时绑带碰腰梁的可能。先装后托，用惰性配重模拟电池 235 g、电控 100 g 和绑带软垫 10 g，装载合计约 345 g，已装的绑带和软垫计入该数。观察托架下沉、夹带、髋部间隙和插头走线。如有夹压、卡滞或明显变形就停止。暂不建议整机批打、带电翻滚或实机跌落。'''
for name in ['battery/README','guide/README','guide/shell','guide/hips','guide/module','guide/pictures','neck/README']:
 p=K/(name+'.md');s=(D/'P6B_FDM'/(name+'.md')).read_text()
 if name!='neck/README':s=s.replace('P6B',label)
 s=s.replace('1,116.99',f'{net:,.2f}').replace('1,625.94',f'{total:,.2f}').replace('3,393.94',f'{weight:,.2f}').replace('28.345 g','24.757 g').replace('38.44 g','38.56 g').replace('在 P6 包内','在 '+label+' 包内').replace('复核脚本位于完整研究包的 probe/assembly 目录。','复核结果见[路径记录](assembly_check.json)。')
 if name in ('battery/README','guide/shell','guide/README'):s=s.replace('\n\n','\n\n'+notice+'\n\n',1)
 if name=='guide/shell':s=s.replace('## 合壳前','## 合壳前\n\n核对[密度演化与新壳](../density.html)。确保窗棱没有支撑残留或裂纹，内部线束不能越过孔缘或进入活动下喙、颈轴和髋部的运动范围。')
 if name=='neck/README':s=s.replace('\n\n','\n\n'+label+' 沿用了右壳原有避让槽。下方独立净距记录为 P6B 局部检查，当前打印参数和重量已更新。\n\n',1)
 p.write_text(s)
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
names={'head_L':'左头壳','head_R':'右头壳','face':'前面板','lower_bill':'活动下喙','body_L':'左躯壳','body_R':'右躯壳'}
restore=read(H/'restore.json')
old=read(D/'P6D_FDM/checks/change.json')
for root in [T,K,R]:
 cp(H/'overlay.png',root/'overlay.png')
 cp(H/'restore.json',root/'restore.json')
for f in ['overview.png','density.html']:cp(T/f,R/f)
for k in names:
 assert sha(T/'print'/(k+'.stl'))==restore[k]['sha256_BDEF'][3 if F else 2]
 assert change[k]['sha256']==sha(T/'print'/(k+'.stl'))
mt=sum(q['mass_g']for q in change.values())
base=f"""# MicroDuck SM30BL · {label} {'头壳加强版' if F else '轻量版'}

**用于试装。** 六个外观件保留原有接口、承力边和关节让位。沿用 15 轴、完整颈部和可动下喙，无护架。外壳切片估计净重 {mt:.2f} g，235 g 电池下整机估重 {weight:,.2f} g。现阶段不建议据此整机批印或在实机上做跌倒起身。

[拖动查看真实计算过程](density.html) · [旧孔对照与验证记录](review.md) · [打印件清单](打印件清单.csv) · [分盘清单](分盘清单.csv)

![由密度场提取开窗](overview.png)

## 六件的净重与开窗

| 零件 | P6B 原壳 g | P6D 参数开孔 g | {label} g | 新增窗口数（相对 P6B） |
|---|---:|---:|---:|---:|
"""
for k,name in names.items():
 c=change[k]
 base+=f"| [{name}](print/{k}.stl) | {c['before_g']:.3f} | {old[k]['mass_g']:.3f} | {c['mass_g']:.3f} | {c['windows']} |\n"
base+="""
P6E 与 P6F 只在左右头壳上有区别。两种方案取同一前面板、下喙和躯壳。请成对使用同一版本的头壳。开窗边缘需清理支撑，线束不要露出或进入活动范围。下喙底板的五个通孔可能漏掉小物件。不要用面板提起整机。

"""+notice+"\n\n"
(T/'README.md').write_text(base+f"""## 五盘外壳试装件

每盘一次，含支撑及外沿估计共 {'349.84' if F else '346.95'} g。只换外壳时不必重打脚掌。整机包 02 盘包含面板和两个脚掌，切勿重复打印。

[02 单独面板](plates/02_face.3mf) · [09 左右躯壳](plates/09_body.3mf) · [10 下喙](plates/10_bill.3mf) · [11 左头壳](plates/11_head_L.3mf) · [12 右头壳](plates/12_head_R.3mf)

"""+printset)
(K/'README.md').write_text(base+f"""## 整机分阶段试装

先按[装配手册](guide/README.md)试量规、单轴与左踝，再核对[双髋](hips/README.md)、[颈根](neck/README.md)、[止挡](stop/README.md)和[后托](battery/README.md)。新壳见[装配图](guide/pictures.md)及[合壳步骤](guide/shell.md)。按[质量表](guide/实称记录.csv)记录实际重量，仿真需依实物校准。

13 个分盘文件共 15 次任务，05 盘三次。整机 83 个装机打印件预计净重 {net:,.2f} g，量规、外沿和支撑计入后整套约 {total:,.2f} g。改动的盘是 02、09、10、11 和 12。02 含双脚掌与新面板，已打的脚掌请从该盘移除。其余盘保留原件。

![分盘设置](分盘图.png)

"""+printset)
review="""# 六件外壳的拓扑优化与验证

[返回总览](README.md) · [逐轮密度记录](density.html) · [旧孔三维布尔核验](restore.json)

## 旧孔有没有限制这次优化

P6D 的参数化减重孔没有传给求解器。前面板直接取 P6B 打印网格，头壳、躯壳及下喙使用 P6C 装配坐标下的同一份 P6B 原壳。逐三角形比对后，五件配准的最大顶点误差低于 0.000017 mm。螺丝孔、活动让位与原生开口不予填实。各可设计区从均匀密度开始，非设计区保持不变。

![前面板旧孔对比](overlay.png)

用 P6B 实体减去 P6D 实体得到旧窗的三维空间，再与新版实体求交。百分比按旧孔总体积加权。此处是 CAD 体积，包含阈值、最小特征和圆角处理的影响，不能直接换算成打印克数。

| 零件 | P6D 旧窗 mm³ | P6E 恢复 mm³ | P6E 比例 | P6F 恢复 mm³ | P6F 比例 |
|---|---:|---:|---:|---:|---:|
"""
for k in [*names,'all']:
 group=[restore[k]] if k in names else list(restore.values())
 v=sum(x['P6D_windows_mm3']for x in group);e,f=[sum(x[t]['restored_mm3']for x in group)for t in 'EF']
 review+=f"| {names.get(k,'六件合计')} | {v:,.1f} | {e:,.1f} | {100*e/v:.1f}% | {f:,.1f} | {100*f/v:.1f}% |\n"
review+="""
## 优化方法与边界

有限元密度法（SIMP）在规定材料预算下最小化多工况归一化柔度。每轮重新求解位移、用应变能计算灵敏度，通过密度滤波和最优性准则更新。各求解器都用方向导数差分检查了梯度。保留区、载荷、预算和制图工艺由设计者指定。提取等密度轮廓并圆整、限制窄边、去掉小孔后重新复核 STL。密度变量控制去留，与切片填充率分开。迭代有上限，未证明全局最优。

- **两片头壳**用 1 mm 八节点三维单元，左、右各 17,946 和 19,473 个自由变量，固定安装座，在喙沿、前额、前角、侧面、后侧和顶部六处分别加载。密度滤波半径 4.6 mm，柔度按五次幂平均。可变区体积分数 P6E 为 38%，P6F 为 59%，均记录初始状态与 50 次更新。以 1.0 和 0.8 mm 两档网格复核，最差工况刚度相对 P6B 约为 85.3% 与 95.5%。原八段轨迹的 799 个近地顶点均保留。两头壳新孔间最小距离分别约为 3.51 mm、4.45 mm。
- **前面板**用 9,833 个变量，七项面内加载，190 轮。与 P6D 可比的四项面内测试最低相对刚度由 54.2% 提高至 65.9%。计入侧边等辅助载荷，另一组七项细网格复核最弱处仅 22.6%。三维按压顶缘的相对刚度由 84.6% 降至 82.1%。
- **躯壳**用三维弹性、沿壁厚共享变量，左右共 5,627 个变量，44 轮。对安装位和后托加载，所测最低相对刚度约 99.94%。沿指定投影方向保留电池遮挡，斜向和线束仍需实测。原 9 mm 绑带存在下沉后碰腰梁的风险。
- **活动下喙**的两档网格共用 3,038 个变量，六项加载，53 轮。复核四档网格，最低竖向刚度约 94.2%，前后向约 80.5%。保留轴耳、横筋和夹持沿。

相对刚度仅代表所选线弹性静载工况，不能推算抗冲击、层间强度、裂纹、螺钉预紧、疲劳或跌落寿命。P6F 比 P6E 多约 4.26 g，优先考虑它做头壳局部试装。两者都未做实物破坏试验。

## 重量、颈部与起身

| 项目 | P6B 原壳 | P6D 参数开窗 | P6E 轻量 | P6F 加强 |
|---|---:|---:|---:|---:|
| 六件逐件切片净重 g | 221.80 | 200.08 | 192.71 | 196.98 |
| 含 235 g 电池整机 g | 3393.94 | 3372.21 | 3364.85 | 3369.11 |
| 站姿颈俯仰等效惯量 kg·m² | 0.019011 | 0.018581 | 0.018450 | 0.018581 |
| 站姿颈俯仰重力矩绝对值 N·m | 0.2519 | 0.2551 | 0.2534 | 0.2530 |

六件的净重不含支撑，整机估重采用逐件切片结果。开窗可能增加支撑。惯量比较锁定其余关节，静态力矩变化很小，没有证据表明复杂动作已得到显著力矩裕量。

重新计算质量、重心、惯量和预载，复用 P6C 反馈控制和原接触代理，未重新训练策略。按每毫秒对更新后的 CAD 做额外跨连杆相交和二次止挡检查。每条轨迹长 18.5 s，前 2 s 落地，末 1 s 要持续站稳且双脚承重。此表同时要求几何检查通过。三组沿用旧种子，属于对比回归。

| 项目 | P6D | P6E | P6F |
|---|---:|---:|---:|
| 八种标称姿态 | 8/8 | 8/8 | 8/8 |
| 常规扰动 | 64/64 | 62/64 | 62/64 |
| 扩展扰动 | 39/48 | 33/48 | 39/48 |
| 常规起身头颈力峰值 90 分位 N | 97.8 | 92.1 | 98.8 |
| 常规起身头颈力最大值 N | 120.1 | 289.0 | 297.0 |

常规组含 230–240 g 电池、摩擦系数 0.66–0.84、力矩比例 95%–100%、延迟 1–4 ms。扩展组分别为 200–300 g、0.55–0.90、90%–100%、0–7 ms。头颈力取起身阶段合计法向力 5 ms 滑动平均峰值。刚体接触模型未包含壳体挠曲，相交后的数据只供诊断。

- P6E 常规 left4 未站稳，right5 虽站稳但后托与左踝插头相交 4 ms。
- P6F 常规 fl4 未站稳，back0 虽站稳但 head_pitch_yaw 与 head_roll/F03_drive_cheek 相交 2 ms。
- 两版分别复核了 37 段装配路径、44,830 个采样姿态，未检出装配路径相交。此项不覆盖运动干涉。两版均未通过更严格的关节行程与主动速度联合判据。不要直接移植到实机。

"""+notice+"\n"
for root in (T,K,R):
 (root/'review.md').write_text(review)
intro=(D/'P6D_Sim/README.md').read_text().replace('P6D',label).replace('轻量外壳仿真与检查','六件拓扑优化外壳 · 仿真与检查').replace('0.397 m','0.400 m' if F else '0.397 m').replace('优先用 [seat.xml]', '[旧孔对照图](overlay.png) · [六件密度演化](density.html) · [SIMP 数据与代码](study/README.md)\n\n优先用 [seat.xml]')
(R/'README.md').write_text(intro)
study=R/'study'
for pattern in ['head/*.py','head/*.cpp','head/mounts.json','head/v38/*','head/v59/*','head/v38_30/*.json','head/v38_40/*.json','head/v59_73/*.json','head/selected/*.json','head/firm/*.json','face/*.py','face/*.json','face/README.md','face/density.png','face/web/*','body/*.py','body/*.json','body/*.cpp','body/*.npz','body/iterations.png','body/README.md','body/t50/*.json','bill/*','sim/*.py','strong/sim/*.py','assembly/*.py','assembly/paths.json','strong/assembly/*.py','work/*.py','work/slice.mjs','view.py','player.html','poster.py','overlay.py','restore.py','restore.json']:
 for f in H.glob(pattern):
  if f.is_file() and f.suffix not in ['.so','.pyc','.stl']:cp(f,study/f.relative_to(H))
for v,d in [('D',D),('E',D),('F',H/'strong')]:
 s=d/('P6'+v+'_Sim')
 for f in ['data/results.csv','data/results.json','rl/selftest.json','data/neck_inertia.json']:
  cp(s/f,study/'comparison'/('P6'+v+'_'+Path(f).name))
for k in names:
 for d in ['P6B_FDM/print','P6D_FDM/print','P6E_Skins/print','topo/strong/P6F_Skins/print','P6C/P6/simulation/assets']:
  cp(D/d/(k+'.stl'),study/'geometry'/d/(k+'.stl'))
for f in ('restore.py','overlay.py','restore.json'):cp(H/f,study/'geometry/topo'/f)
(study/'README.md').write_text("""# 六件外壳 · 有限元拓扑优化工作记录

[仿真说明](../README.md) · [试验结果与限制](../review.md) · [拖动查看各轮密度场](../density.html) · [实体对照](../overlay.png)

## 独立复核旧孔

geometry 目录只含对照用几何及两个脚本，按下列命令可单独核算三维差集和交集。先复制到工作副本，输出会重写 geometry/topo/restore.json。P6B、P6D、P6E、P6F 网格依次对应 sha256_BDEF。核算需要 NumPy、Trimesh、SciPy 与 manifold3d。装配坐标网格不用于打印。

```sh
python -B geometry/topo/restore.py
```

## 原始求解记录

- [面板](face/README.md)、[躯壳](body/README.md)和[下喙](bill/README.md)共用同一组结果。相同零件的说明沿用 P6E 名称。
- 头壳 head/v38、head/v59 对应轻量与加强版。fieldL.npz、fieldR.npz 中 xyz 为单元中心，fixed 为保留掩码，rho 为逐轮密度。traceL.json、traceR.json 记录载荷、相对刚度、目标、密度变化和导数核对。v38_30 左与 v38_40 右为 P6E，v59_73 双侧为 P6F。后缀代表提取阈值的百分数。selected 和 firm 含最终轮廓及间距检查。
- [P6D 回归](comparison/P6D_results.csv)、[P6E 回归](comparison/P6E_results.csv)、[P6F 回归](comparison/P6F_results.csv)逐行保留各次结果，both 为站稳并通过几何复核，strict 为更严格的关节判据。

## 在原始工程副本中复算

单独运行仿真或三维旧孔核算无需原工程。重做拓扑优化、制图和切片的脚本沿用原项目相对路径，需要原工作区中的 P6B_FDM、P6C、P6D_FDM、light、head_review 和本地切片环境。将本目录下各研究子目录放回 p6dev/topo 的副本。CuraEngine WASM 和打印机定义未重复分发。图表还使用 macOS 字体、Pillow、Shapely、scikit-image 与 contourpy。以下操作会更新副本中的求解记录。

进入 p6dev/topo/head 后执行以下命令。其余三组见各自说明，仿真同步见 sim/sync.py 与 strong/sim/sync.py。

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
c++ -O3 -std=c++17 -fPIC -shared spd.cpp -o spd.so -framework Accelerate
for side in L R
do
  python -B simp.py "$side" 38
  python -B simp.py "$side" 59
done
python -B batch.py LR
python -B tune.py L
python -B check.py 0.8 v38_30 v38_40 v59_73
python -B choose.py
python -B firm.py
```
""")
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
