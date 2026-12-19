from parts import *
from markdown_it import MarkdownIt
import re,os
K=P
Z=D/'P6G_Study'
md=MarkdownIt('commonmark').enable('table')
def cp(a,b):
 b.parent.mkdir(exist_ok=True,parents=True);shutil.copyfile(a,b)
def doc(f,s):
 f.parent.mkdir(parents=True,exist_ok=True);f.write_text(s)
def tab(f):return list(csv.reader(f.open(encoding='utf-8-sig')))
def html(root):
 for f in root.rglob('*.md'):
  if "licenses"in f.parts or (root==Z and f.parent!=Z):continue
  s=f.read_text();page=md.render(s)
  def htmlref(m):
   name=m.group(1)
   if '://'in name or 'licenses/'in name:return m[0]
   return 'href="'+name.replace('README.md','index.html').replace('.md','.html')+'"'
  page=re.sub(r'href="([^"]+\.md)"',htmlref,page)
  path=f.with_name('index.html'if f.name=='README.md'else f.stem+'.html')
  path.write_text('<!doctype html><html lang="zh-Hans"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>'+s.splitlines()[0].strip('# ')+'</title><style>*{box-sizing:border-box}body{font:16px/1.84 system-ui,-apple-system,"PingFang SC",sans-serif;max-width:1080px;padding:30px 5vw 60px;margin:0 auto;color:#13353a;background:#f8faf7}h1,h2{line-height:1.35}h1{font-size:clamp(26px,4vw,36px);border-top:6px solid #166f68;padding-top:22px}h2{margin-top:32px}a{color:#00746a;text-underline-offset:4px}strong{color:#994918}img{max-width:100%;height:auto}table{display:block;max-width:100%;width:fit-content;overflow:auto;border-collapse:collapse;font-size:15px}th,td{border:1px solid #d4dfd9;padding:.48em .78em}th{background:#133d41;color:white}tr:nth-child(even){background:#edf3f1}pre{background:#e5f2ed;padding:16px;overflow:auto}code{overflow-wrap:anywhere}</style><body>'+page+'</body></html>')
def inplace():
 m=read(P/'checks/manufacturing.json')
 q=read(P/'simulation/seat.mass.json');w=sum(row['mass_g']for row in q)
 dst=P/'guide'
 for f in (D/'assembly').glob('*'):
  if f.name.startswith('step_')or f.name in ['合拢检查.csv','paths.json','hits.json','audit.log','render.log']:cp(f,dst/f.name)
 a=tab(dst/'合拢检查.csv')[1:]
 assert len(a)==37 and sum(int(b[-2])for b in a)==44830 and sum(int(b[-1])for b in a)==0
 cert=dict(poses=44830,segments=37,intersections=0,images=37,model=sha(S/'seat.xml'),surface=read(S.parent/'geom/seat_intervals.json')['surface_sig'],print_sha={f.name:sha(f)for f in (P/'print').glob('*.stl')})
 assert len(list(dst.glob('step*.png')))==37
 save(dst/'assembly_check.json',cert)
 z=tab(A/'guide/实称记录.csv')
 for t in z:
  if t[0] in m['parts']:t[2]=str(round(m['parts'][t[0]]['net'],3))
  if t[0]=='主机总重':t[2]=str(round(w,3))
 table(dst/'实称记录.csv',z)
 unique=read(D/'changes.json')
 for a in [D/'changes.json',D/'zero.json',D/'roll_mouth.csv',D/'coupled.json',D/'rangeF.json',D/'rangeG.json',D/'core/plug_clearance.json',D/'core/head_clearance.json',D/'core/horn_check.json',D/'neck/extra/vp1/report.json',D/'neck/fit_check.json',D/'neck/sweep.json',D/'neck/legacy.json']:
  cp(a,P/'checks'/a.name)
 for grp in ['core','neck','leg','joint']:cp(D/grp/'summary.json',P/'checks'/(grp+'.json'))
 tray=read(P/'checks/slicing/rear_tray.json')
 cp(P/'checks/slicing/rear_tray.json',P/'battery/checks/slicing.json')
 com=next(row['com_cad_mm']for row in q if row['key']=='rear_tray')
 torep={'P6F':'P6G','1,092.16':f"{m['net_solo_g']:,.2f}",'1,625.96':f"{m['filament_with_gauges_g']:,.2f}",'3,369.11':f"{w:,.2f}",'128.79':f"{m['start_3_g']:.2f}",'51.96':f"{tray['mass']:.2f}",'396.96':f"{345+tray['mass']:.2f}",'130.22':f"{tray['total_g']:.2f}",'−65.52, 0, 176.10':', '.join(f'{t:.2f}'for t in com),'两侧桁架':'两侧腹板','../density.html':'../compare.html'}
 for f in A.rglob('*.md'):
  name=f.relative_to(A)
  if len(name.parts)<2 or 'licenses'in name.parts:continue
  s=f.read_text()
  for a,b in torep.items():s=s.replace(a,b)
  if name.parent.name in ['hips','neck','stop','battery']:
   s=s.replace('\n\n','\n\n**版本说明**　以下沿用早期试装方法。历史图片与局部试验记录只对应当时的原件。当前几何、切片重量和适用范围以[本轮复核](../review.md)和[装机清单](../打印件清单.csv)为准。\n\n',1)
  if str(name)=='stop/README.md':
   s=s[:s.index('| 替换件')]+'三处承力面几何已保留。P6G 左右大腿止挡接触角为约 54.025°，颈前杆为约 55.025°。三者在装配坐标系内重新核验过，切片用量见[清单](../打印件清单.csv)。下列支撑可达性记录是先前版本的检查数据，打印前须重新检查支撑路径。\n\n'+s[s.index('新增几何离底板'):]
   s=s.replace('沿用原 F01、F02','采用本包 F01、F02')
  if str(name)=='hips/README.md':
   s=s.replace('换这两件，继续使用原来的 F01、F02、F03、F04 和 SM30BL。','使用本包的两种髋桥和单轴模组，配 SM30BL。')
   for k in ['left_roll_pitch','right_roll_pitch']:
    z0=read(P/'checks/slicing'/(k+'.json'));a=' × '.join('%.2f'%v for v in m['parts'][k]['size_mm'])
    s=re.sub(r'^\| '+k+r'\.stl .*$',f"| {k}.stl | {a} | {z0['layers']} | {z0['mass']:.2f} g | {z0['total_g']:.2f} g |",s,flags=re.M)
  if str(name)=='guide/README.md':
   s=s.replace('只用本包','本次更新 14 种打印件，先做断电局部试装。两个头部连接件经过微小落床校正，保留导入朝向，尤其注意头部俯仰偏航桥的首层附着和窄边。\n\n只用本包',1)
  doc(P/name,s)
 return m,w
def studies():
 Z.mkdir(exist_ok=True)
 for sub in ['core','neck','joint','leg']:
  for f in (D/sub).rglob('*'):
   if not f.is_file()or f.suffix not in ('.py','.cpp','.sh','.md','.json','.npz','.npy','.txt','.csv','.png','.jpg','.stl','.log'):continue
   rel=f.relative_to(D/sub)
   if rel.parts[0]in ['trials_debug','candidates'] or '__pycache__' in rel.parts:continue
   if rel.parts[0]=='trials':
    if sub!='joint' or rel.parts[1]not in ('m24','34','m40'):continue
   if 'extra' in rel.parts and f.suffix=='.stl' and 'vp1'not in rel.parts:continue
   if f.suffix=='.log' and f.stat().st_size>1000000:continue
   cp(f,Z/sub/rel)
 # Include the prior six shell solves and the unmodified baseline geometry.
 for f in (base/'P6F_Sim/study').rglob('*'):
  if f.is_file()and f.suffix not in ('.pyc','.so','.html')and '__pycache__'not in f.parts:cp(f,Z/'shell'/f.relative_to(base/'P6F_Sim/study'))
 for f in (A/'print').glob('*.stl'):cp(f,Z/'baseline'/f.name)
 for f in (P/'checks/slicing').glob('*.json'):
  if (P/'print'/(f.stem+'.stl')).exists():cp(f,Z/'slicing'/'final'/f.name);cp(A/'checks/slicing'/f.name,Z/'slicing'/'P6F'/f.name)
 for k,v in read(D/'changes.json').items():
  cp(D/'slices'/v['mesh_sha256'][:16]/(k+'.json'),Z/'slicing'/'trials'/(k+'.json'))
 for p in D.glob('*.py'):
  if p.name not in ['thumb.py','check_inputs.py','document.py','pack.py']:cp(p,Z/'integration'/p.name)
 for name in ['work/slice.mjs','work/common.py','work/arrange.py','work/sheet.py','work/slice.py','assembly/paths.json','assembly/frame.py','assembly/audit.py','viewer.html','testall.sh','extra.sh']:cp(D/name,Z/'integration'/name)
 for name in ['changes.json','matched.json','rangeF.json','rangeG.json','zero.json','coupled.json','roll_mouth.csv','walkF0.json','walkF3.json','walkG0.json','walkG3.json','stop.log','first/matched.json','first/changes.json','first/results.csv']:
  cp(D/name,Z/'test'/name)
 for t,v in [('P6F',base/'P6F_Sim'),('P6G',R)]:cp(v/'data/results.csv',Z/'test'/(t+'.csv'))
 cp(A/'licenses/UPSTREAM_MODELS.md',Z/'licenses/UPSTREAM_MODELS.md')
 for f in (A/'licenses').rglob('*'):
  if f.is_file():cp(f,Z/'licenses'/f.relative_to(A/'licenses'))
 doc(Z/'README.md','''# MicroDuck P6G · 拓扑优化计算档案

**此目录含未采用的候选，不能整目录送印。** 装机请使用 P6G_FDM 中的清单与同名打印件。逐件审核见[对照表](逐件取舍.csv)及[验证报告](review.md)。

## 查阅顺序

1. 从 joint、core、leg、neck 的 README.md、summary.json 和求解记录查看各组的材料恢复、约束、灵敏度校验与网格复核。候选目录中的 print 含 21 种候选，采用情况由 test/changes.json 的 adopt 和最终清单决定。本包裁去大量中间试切 STL，脚本在原工作区副本中可再生。
2. shell 保存上轮六件的源脚本与密度记录，沿用头壳加强版。其说明中的上一级路径指原 P6F_Sim，当前包另附 shell/geometry 的旧孔复核文件。baseline 是 P6F 的 27 件打印底模。
3. slicing 下对比同参数单件切片。trials 收录本轮全部 21 种主候选，final 为最终选择。其余件数与多次分盘计数以完整打印包为准。
4. test 下有旧版和新版每条起身的结果，matched 记录把新轨迹上发生几何相交的帧放回旧模型核对的结果。first 为排查舵盘问题的中间版本，不能当作最终整机数据。
5. integration 中保存质量及坐标同步、装配路径验证、止挡复核、同姿态惯量和行走评估等脚本。SIMP 的密度变量表示可设计单元的材料占用，切片填充率另设。使用有限个静载和数值网格，无法证明全局最优。

## 复算环境

这是原项目的研究补充。求解和加工脚本需要放回原工程副本的 p6dev/alltop 相应位置，保留 compact_small、agile_hardware、fit_42、p4dev、p6dev/topo/strong 和 P6 历史参考件。integration 内的文件对应 alltop 根目录及其子目录。工作流基于 macOS、Python 3.12、Accelerate、SciPy、Trimesh、manifold3d、Shapely、scikit-image 及本地 CuraEngine WASM。切片引擎、编译产物和第三方源码不重复打包。图像重绘还用到 VTK、Pillow 和中文字体。部分试验脚本会写回工作目录，请在副本操作。

运行整机仿真无需历史工程，使用独立的 P6G_Sim。原模型及改制许可见 licenses。
''')
