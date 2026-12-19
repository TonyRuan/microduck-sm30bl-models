from pathlib import Path
import shutil, csv, re, json, math, html,urllib.parse
from xml.etree import ElementTree as ET
from markdown_it import MarkdownIt
D=Path(__file__).resolve().parent;K=D.parent/'MicroDuck_SM30BL_P4';G=K/'guide'
B=D.parents[1]/'p3dev/MicroDuck_SM30BL_P3/guide'
def table(p):
 return list(csv.reader(p.open(encoding='utf-8-sig')))
def put(name,rows):
 assert len({len(z)for z in rows})==1
 with (G/name).open('w',encoding='utf-8-sig',newline='') as f:csv.writer(f).writerows(rows)
def txt(name):return (B/name).read_text()
def save(name,text):(G/name).write_text(text.strip()+'\n')
for name in ['installation.png','module.md','膝部侧向送钉.csv','预装螺母.csv']:
 shutil.copy(B/name,G/name)
assert sum(int(d[-1])for d in table(G/'预装螺母.csv')[1:])==219
items=table(B/'五金清单.csv')[:-2]
items[0][2]='主机数量，不含护杠'
items.extend([['柔性绑带','宽 9、长约 360–400 mm、单层宜约 0.5 mm，重叠留在后侧',2,'条'],
 ['绝缘软垫','现场按间隙裁切，含两条绑带合计暂估 10 g',1,'套'],
 ['电池主体','GNB45003S10M 3S 4500 mAh，40 × 43 × 79 mm，235 g，核对实物及出线',1,'块'],
 ['电控总成','含绝缘保护及接插件的预留外形 18 × 42 × 75 mm，约 100 g，实物待核',1,'套'],
 ['舵机线束','十五轴总计暂估 57.08 g，另称并核对接口、长度、弯曲空间',1,'套']])
put('五金清单.csv',items)
m=json.loads((K/'checks/mass.json').read_text())
p=json.loads((K/'simulation/trainer.mass.json').read_text())
nominal=sum(x['mass_g'] for x in m)
delta=sum(x['mass_g']for x in p)-nominal
assert abs(nominal-3393.508)<.005 and abs(delta-306.841)<.01
def rowsum(k):return sum(v['mass_g']for v in m if v['key']==k)
meas=[table(B/'实称记录.csv')[0]]
for row in table(B/'实称记录.csv')[1:]:
 k=row[0]
 if k in ['cargo','合计']:continue
 row[2]=round(rowsum(k),3)
 assert row[2]>0
 meas.append(row)
for k,n in [('battery','电池本体，按实物复核插头和出线'),('electronics','电控总成，含绝缘保护和连接件'),('pads_straps','绑带两条与全部软垫')]:
 meas.append([k,'1 套',round(rowsum(k),3),'',n])
assert abs(sum(float(row[2])for row in meas[1:])-nominal)<.01
meas.extend([['主机总重','1 台',round(nominal,3),'','含电池，不含护杠和量规。直接称整机，勿与明细再相加'],
 ['护杠净增量','选装 1 对',round(delta,3),'','含新增与替换五金，实称安装后减安装前'],
 ['带护杠总重','1 台',round(nominal+delta,3),'','独立复称，勿再加上主机总重']])
put('实称记录.csv',meas)
q=ET.parse(K/'simulation/balance.xml')
key=q.find('.//key[@name="stand"]')
stand=[math.degrees(float(x))for x in key.attrib['qpos'].split()[7:]]
joints=q.findall('.//body/joint')
assert len(joints)==15
cal=[['动作序号','模型轴名','关节','仿真站姿角 °，仅供辨向','实物总线 ID','机械零位读数','正方向','实测最小角 °','实测最大角 °','插头及线束','备注']]
for row,j,a in zip(table(B/'舵机标定记录.csv')[1:],joints,stand):
 assert row[1]==j.attrib['name']
 cal.append(row[:3]+[round(a,3)]+['']*7)
put('舵机标定记录.csv',cal)
seq=[]
for line in table(B/'装配顺序.csv'):
 row=[z.replace('影片固定','图中固定').replace('P3 的第 4 孔','第 4 孔').replace('样块及四螺母','两条绑带及四螺母') for z in line[:-1]]
 if row[0]=='31A':
  row[6]='后托预置 4 枚 M3 螺母和两条单层绑带，不加载荷。从后向前推入并托住。'
 if row[0]=='33':row[6]='右躯壳，另从两侧锁 4 颗托架 M3×14。护杠后续按专页逐侧换长钉。'
 seq.append(row)
 if row[0]=='33':seq.append(['33A','电池与电控空样块','rear_tray','开口',0,'+1.00000 0 0','从后面试装电池样块、隔垫、电控样块，核对走线与绑带，再按反序抽出。','两件空样块及软垫','托架与躯壳'])
seq.append(['38','电池和电控总成','rear_tray','开口',0,'+1.00000 0 0','先断电核对实物外形和线束，确认无夹挤再安装。护杠版本另见 rails 说明。','电池、软垫与电控','整机'])
assert sum(int(d[4])for d in seq[1:])==144
put('装配顺序.csv',seq)
print('CSV OK',nominal,delta)
steps=table(D/'assembly.csv')
assert len(steps)==38 and sum(int(x[-1]) for x in steps[1:])==0
assert sum(int(x[-2])for x in steps[1:])==44830
shutil.copy(D/'assembly.csv',G/'合拢检查.csv')
hips=txt('hips.md').replace('[装配演示](assembly.mp4)','[分步图](pictures.md)').replace('视频中的插值参数','路径插值参数')
hips=hips[:hips.index('左侧从视频')]+'''以下为 P4 的对接方向示意，橙色为对接件，绿色与它一起移动。按本包 [打印件清单](../打印件清单.csv) 选择左右件，[腰梁与四块髋桥](../structure/README.md) 使用新版减料结构。''' +hips[hips.index('先用两套单轴'):]
hips=hips[:hips.index('## 最窄处要看哪里')]+'''## 首件检查

- 18、27 倾斜合拢时，重点看偏航桥窗口与偏航 F03 边缘。沉头螺钉应齐平，桥口不得卡住驱动板。
- 30、31 检查腰梁与偏航桥、横滚 F01 的距离，重点看左偏航桥切口、腰梁根部和各螺钉座。安装面贴合前先确认线束、插头和螺母完全就位。若有局部发白、裂纹、孔位偏移或轴承偏载，停止装配。
- 图中可视网格按 [装入采样记录](合拢检查.csv) 做过离散复核。工具、实际插头、线束和紧固件几何仍需试装。清理支撑和毛刺，保留承力截面。
'''
save('hips.md',hips)
sh=txt('shell.md')
sh='''# 躯壳、电池后托和头壳

[总装](README.md) · [分步图](pictures.md) · [电池与电控](../battery/README.md)

**31A 只装空托架。** 两片躯壳锁好之后再试电池和电控空样块。左右以机器鸭自身为准，X 朝喙，Y 朝左，Z 朝上。表中给出离开最终位置的起始偏移，单位 mm。保持零件朝向不变，沿直线移回安装面。遇阻先退出检查。

## 合壳前

'''+sh[sh.index('- 两片躯壳重点'):sh.index('- 两片躯壳对腰梁')]+'''
## 31A　放空后托

![P4 空托由后向前送入](step_31A.png)

1. [rear_tray](../print/rear_tray.stl) 的大开口朝后，底部走线槽向后敞开。两侧各有一对耳孔，靠后的孔更高，前后孔心相差约 20.8 mm，高差约 35.5 mm。先清理四耳内侧、前壁槽及上板内侧残留支撑。
2. 在四耳内侧各放一颗普通 M3 六角螺母。两条宽 9 mm 绑带沿前壁穿过，前面只走一层，重叠段留到后方闭合。优先选约 0.5 mm 厚的柔性绑带，避免硬扣。绑带留松，上下两端分开。
3. 外部托好腰梁和双腿。将空托从后方沿 +X 平推，保持螺母和绑带在位，临时托住。先装托架，再装两半躯壳。

'''+sh[sh.index('## 32 至 34'):]
sh=sh.replace('配重和布线','绑带和布线').replace('第 34 步按颈部工序连接。','''**第 33A 步**从后面推入电池空样块、软垫和电控空样块，模拟走线，检查两条绑带能否在后侧闭合，再按相反顺序抽出。详见[断电试装](../battery/README.md)。若需选装[起身护杠](../rails/README.md)，在完成 37 后、装入真电池前逐侧更换紧固件。

![后托开口及绑带位置](../battery/harness.png)

第 34 步按颈部工序连接。''')
sh+='''\n## 38　断电核对上机件

正式装入顺序仍是电池、隔垫、电控、闭合绑带。先检查[电池托的要求](../battery/README.md)，包括出线方向、连接器和最窄间隙。实物电控的外壳和插头超出预留空间时先修改布置。带护杠与不带护杠的质量、接地形态和仿真配置分别处理。\n'''
save('shell.md',sh)
pic=txt('pictures.md').replace('# P3','# P4').replace('[视频](assembly.mp4)','[后托与外壳](shell.md)')
pic=re.sub(' · [0-9]+分[0-9.]+秒','',pic)
pic=pic.replace('各图取自装入过程中的一个位置。','图像由当前 P4 主机网格生成，画面中的 q 表示当前示意位置的路径参数。各图用于辨认装入方向。')
pic=pic.replace('## 34　trunk','''## 33A　试装电池和电控空样块

按[后托试装图](../battery/README.md)从后向前推入两个空样块，模拟线束、软垫和绑带后，按反序取下。

![试装顺序](../battery/installation.png)

## 34　trunk''')
pic+='''
## 38　电池与电控

选装[护杠](../rails/README.md)时先拆下电池，逐侧完成安装。按[电池与电控说明](../battery/README.md)复核外形和引线，断电试装。完成后复称，记录[实称数据](实称记录.csv)。

![后托与出线位置](../battery/harness.png)
'''
save('pictures.md',pic)
doc=txt('README.md')
lead='''# MicroDuck P4 · SM30BL 装配手册

**先打量规和左踝，再试双髋、腰梁和后托。** 先用两个轻量空样块核对电池空间和线束，完成一次完整拆装再继续。腰梁、四块髋桥、后托均按本包新版取件。

[主机分盘图](../分盘图.png) · [逐步图解](pictures.md) · [装配顺序](装配顺序.csv) · [五金清单](五金清单.csv) · [螺母预装](预装螺母.csv) · [舵机标定](舵机标定记录.csv) · [实称记录](实称记录.csv)

## 打印与选配

| 组件 | 如何取件 | 预计质量 |
|---|---|---:|
| 主机 | [13 份摆盘](../分盘清单.csv) 共 15 次，05 打 3 次，其余各 1 次。也可按 [STL 清单](../打印件清单.csv) 单件打印 | 83 件净 1,116.56 g |
| 电池后托 | 04 盘已含 1 件。[电池与电控空样块](../battery/README.md) 从单独目录取用，先量后装 | 托架 51.96 g，两个样块约 35.65 g |
| 起身护杠 | [独立选装件与五金表](../rails/README.md)，两侧共 6 个打印件，长弧板建议可用热床至少 230 × 230 mm | 含替换五金净增 306.84 g |

主机分盘按可用 220 × 220 mm 热床、PETG、0.4 mm 喷嘴和线宽、0.20 mm 层高核对。3MF 含模型和摆放位置，切片参数按分盘图设置。保持毫米、100% 和给定朝向，选择按层打印，先看支撑与外沿是否进入机器禁印区。主机含量规与支撑共耗料约 1,625 g，另加两个空样块。量规、空样块均不装机。

主机按 235 g 电池、100 g 电控、10 g 绑带及垫片估算，装配约 **3,393.51 g**，带一对起身护杠约 **3,700.35 g**。不装护杠时按主机五金表保留短钉。选装时先完成本体，取出电池，按护杠页逐侧替换 4 颗髋部 M3×8 和 2 颗后托 M3×14。两种状态须匹配各自的仿真和控制参数。

'''
doc=lead+doc[doc.index('## 首件从哪里开始'):doc.index('## 另外两个要点')]+'''## 双髋与后托首件

[双髋与腰梁](hips.md)可用一盘 05 的四套单轴、03 的两对桥及 04 的一根腰梁试装。首件可拆回用于整机。按 [P4 结构说明](../structure/README.md) 检查左偏航桥窗口、腰梁根部和螺钉座。有卡阻先排查打印尺寸、沉头、毛刺和支撑残留。

04 的空后托先做独立试配。前面只走单层 9 mm 宽绑带。按 0.7 mm 带厚计算，与腰梁仅余 0.21 mm。建议选约 0.5 mm 薄带，重叠段留在后部。按[电池托说明](../battery/README.md)复核出线与绝缘。电控仅为外形和质量预留，实际板卡、插头和布线仍需核实。

![新后托的装配位置](../battery/installation.png)

'''+doc[doc.index('## 工具、方向与预装'):doc.index('## 数字复核的边界')]
doc=doc.replace('具体间隙和刚度见[本版复核记录](../hardware/README.md)。','首件检查完成后记录实际间隙和零位。').replace('视频橙色','图中橙色').replace('视频省略','图中省略').replace('或像视频中那样','或像图中那样').replace('，P3 沿','，沿')
doc=doc.replace('11、31A、33、37 的紧固数量另看下表。','第 11 步只补锁。31A、33A、38 无新增模组螺钉，33 和 37 另有额外紧固件。')
doc=re.sub(r'\| 31A、32、33 \|.*', '''| 31A | 四耳预置 M3 螺母，先穿两条绑带，**从背后平推空托架**，临时托住。见[后托与躯壳](shell.md) |
| 32、33 | 先左壳再右壳。各 4 颗 M3×8 接髋偏航固定座，第 33 步另锁四颗托架 M3×14 |
| 33A | 两个空样块依次从后侧装入，试配软垫、出线和绑带后取下 |''',doc)
doc=doc.replace('复查开合 |','''复查开合 |
| 38 | 按需先装双侧护杠，再按[电池页](../battery/README.md)核对实物，断电试装和称重 |''')
doc+='''
## 计算验证范围

[合拢检查](合拢检查.csv)使用 P4 主机可视网格。37 段装入运动按路径参数 q 每隔 0.10 mm 采样，共 44,830 个姿态。对每步随动组与固定组逐对筛查，未检出可视三角面相交。第 11 步仅补锁，最终贴合点和各组内部均不在这项统计内。实际操作时，q 为位置参数，不能当作关节角或螺钉长度。

图解省略螺钉、柔性线缆和载荷。这项装入检查没有覆盖紧固件、工具、线束、打印公差和连续运动。31A 检查空托本体。33A、38 见[电池的独立装入记录](../battery/README.md)，选装护杠见[护杠实装次序](../rails/README.md)。验收前需核对实际间隙、锁固和零位，不能用本表推定整机抗摔或直接执行仿真动作。
'''
save('README.md',doc)
md=MarkdownIt('commonmark',{'html':False}).enable('table')
css='''
:root{font-family:-apple-system,BlinkMacSystemFont,"PingFang SC","Noto Sans CJK SC",sans-serif;line-height:1.82;color:#193438;background:#f5f6f1}
body{margin:0}header{background:#123638;color:#eaf6ed;padding:.95em 1em}nav,main{max-width:1000px;margin:auto}
nav{display:flex;gap:.35rem 1.25rem;flex-wrap:wrap;align-items:center;font-size:.96rem}
nav strong{margin-right:auto;color:#87d7c2;font-size:.93em;letter-spacing:.08em}
nav a{color:#eff9f9;text-decoration:none}a{color:#006d64;text-underline-offset:.25em}a:hover{color:#a94e21}
main{padding:2rem clamp(.9rem,3vw,2.5rem) 5rem;background:#fff}
h1,h2,h3{line-height:1.4;letter-spacing:.01em}h1{font-size:clamp(1.75rem,4vw,2.5rem);margin:.1em 0 .6em}h2{font-size:1.45rem;border-top:1px solid #dce4dd;padding-top:1.4rem;margin:2.5rem 0 1rem}h3{font-size:1.12rem}
main a{font-weight:540}strong{color:#00665e}p,li{overflow-wrap:anywhere}li{margin:.6em 0}ol,ul{padding-left:1.65em}
figure{overflow-x:auto;margin:1.25em 0}table{border-collapse:collapse;min-width:100%;font-size:.95rem}td,th{padding:.65em .8em;vertical-align:top;text-align:left;border-bottom:1px solid #d4e4dd}th{background:#eff5f1;color:#12685d}td:first-child{min-width:6em}tr:nth-child(even) td{background:#fafbf8}
img{display:block;max-width:100%;height:auto;max-height:76vh;object-fit:contain;margin:1.2em auto;border-radius:9px}
footer{border-top:1px solid #d6e0d9;margin-top:2rem;padding-top:1rem}
@media print{header,footer{display:none}main{padding:0}body{font-size:11pt}h1,h2,h3{break-after:avoid}img,tr,figure{break-inside:avoid;max-height:50vh}a{color:inherit;text-decoration:none}}
'''
for f in G.glob('*.md'):
 name='index' if f.stem=='README' else f.stem
 raw=f.read_text()
 title=html.escape(raw.splitlines()[0].lstrip('# '))
 page=md.render(re.sub(r'\]\(([^)]+\.md)\)',lambda m:']('+m.group(1).replace('README.md','index.html').replace('.md','.html')+')',raw))
 page=page.replace('<table>','<figure><table>').replace('</table>','</table></figure>').replace('<img ','<img loading="lazy" ')
 nav='<nav><strong>SM30BL　/　P4</strong><a href="../index.html">整机</a><a href="index.html">装配</a><a href="module.html">单轴</a><a href="hips.html">双髋</a><a href="shell.html">外壳</a><a href="pictures.html">分步图</a></nav>'
 save(name+'.html',f'<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>{title}</title><style>{css}</style></head><body><header>{nav}</header><main id="start">{page}<footer><a href="#start">返回页首</a>　·　<a href="index.html">装配手册</a></footer></main></body></html>')
deferred=set()
for f in G.iterdir():
 if f.suffix not in ('.md','.html','.csv'):continue
 body=f.read_text()
 assert not re.search(r'影片|视频|P3|旧托|250g|assembly.mp4|hardware/|先加载荷',body),f
 for z in re.findall(r'(?:href|src)="([^"]+)"',body) + re.findall(r'\]\(([^)]+)\)',body):
  if '://'in z:continue
  ref=urllib.parse.unquote(z.split('#')[0])
  if (G/ref).exists():continue
  assert ref in ['../structure/index.html','../rails/index.html','../battery/index.html','../index.html'],(f,z)
  deferred.add(ref)
print('Parent HTML targets',deferred)
print('guide files',len(list(G.iterdir())))
