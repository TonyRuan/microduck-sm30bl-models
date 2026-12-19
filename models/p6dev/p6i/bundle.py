from prepare import *
import csv,zipfile,shutil,numpy as np,io
def copy(f,r):
 r.parent.mkdir(exist_ok=True,parents=True);shutil.copyfile(f,r)
def bundle(root,skip=None):
 files={}
 for f in root.rglob('*'):
  rel=f.relative_to(root)
  if not f.is_file()or f.name.startswith('.') or f.name=='SHA256SUMS' or f.suffix in ('.pyc','.so','.dylib')or '__pycache__'in f.parts:continue
  if skip and skip(f,rel):continue
  files[rel]=f
 digest={k:sha(f)for k,f in sorted(files.items())}
 (root/'SHA256SUMS').write_text(''.join(f'{v}  {k}\n'for k,v in digest.items()))
 files['SHA256SUMS']=root/'SHA256SUMS'
 dest=D/(root.name+'.zip')
 with zipfile.ZipFile(dest,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=4) as z:
  for k,f in files.items():z.write(f,str(Path(root.name)/k))
 with zipfile.ZipFile(dest)as z:
  assert z.testzip()is None
  for k,v in digest.items():assert hashlib.sha256(z.read(str(Path(root.name)/k))).hexdigest()==v
 print(root.name,len(files),round(dest.stat().st_size/2**20,2),sha(dest),flush=True)
def fdmpack():
 import trimesh as tr
 record=read(H/'data/parts.json')
 with open(F/'打印件清单.csv','w',encoding='utf-8-sig')as f:
  w=csv.writer(f);w.writerow(['路径','件名','本轮修改','数量','X mm','Y mm','Z mm','壁线条数','顶层','底层','网格填充 %','支撑','附着','单件 g','合计 g','SHA256'])
  total=n=0
  for x in read(V/'results.json')['parts']:
   k=x['id'];a=F/f'print/{k}.stl';b=B/f'print/{k}.stl';m=tr.load(a)
   t=read(F/f'slicing/{k}.json');s=t['settings'];chg=sha(a)!=sha(b)
   assert chg==k.endswith('_shin') and sha(a)==t['sha256']==record[k]['print_sha'] and not t['skips']
   assert m.is_volume and m.is_watertight and m.body_count==1 and abs(m.bounds[0,-1])<.001
   w.writerow([a.relative_to(F),x['name'],'局部让位' if chg else '沿用 vol3 试配包',x['n'],*m.extents.round(3),s['wall_line_count'],s['top_layers'],s['bottom_layers'],round(s['infill_sparse_density'],2),'全域 50°'if t['supports_enabled']else '关',t['adhesion'],round(t['mass'],4),round(t['mass']*x['n'],4),sha(a)])
   n+=x['n'];total+=x['n']*t['mass']
  assert n==83 and abs(total-1017.7109493)<.0001
 for sub in ('knee/README.md','knee/knee.png','knee/clearance.json','knee/assembly.json','knee/points.json','knee/printcheck.json','knee/left_shin_stiff.json','knee/right_shin_stiff.json'):copy(D/sub,F/sub)
 copy(H/'data/parts.json',F/'checks/parts.json')
 for f in ('f01check.json','saddle.npz','locked.sha256','build.py','proxy.py','geom.py','cad/left_shin.stl','cad/right_shin.stl','cad/left_thigh.stl','cad/right_thigh.stl'):copy(D/'knee'/f,F/'knee'/f)
 for f in (D/'knee').glob('*.csv'):copy(f,F/'knee'/f.name)
 for f in (D/'knee').glob('*.py'):copy(f,F/'knee'/f.name)
 z=F/'knee/README.md'
 z.write_text(z.read_text().replace("本目录 print","上级目录 print").replace("依赖原工程","以下脚本及 locked.sha256 的相对路径对应原工作区，依赖原工程"))
 (F/'README.md').write_text('''# MicroDuck P6I · 双膝让位试配包

仅建议做断电局部试配。先用 gauges 的量规核对舵机，再用原大腿与左右新小腿验证全行程、输出轴和副轴同心度、支撑清理、线束和螺钉。若有阻滞，请停止试配。尚未实测层间强度、动态载荷和实际打印公差。起身会依赖限位承力，当前不建议整机批量打印或上电复现。

整机输入取 print 目录中的 27 种 STL，单位 mm，数量按 [打印件清单](打印件清单.csv) 共 83 件。相对上一版 vol3 的 MicroDuck_SM30BL_fit 仅替换 left_shin.stl、right_shin.stl 各一件。不要与 P6G 的旧头壳或旧分盘混用。两个 battery 占位样块及三个量规不计入装机。

按 0.4 mm 喷嘴、0.2 mm 层高、1.75 mm 丝材和材料密度 1.27 g/cm³ 估算。打印件净重 1,017.71 g，不含支撑、外沿和量规。包含电池 235 g、电控及其他硬件的整机估重 3,294.66 g。逐件切片与质量矩在 slicing。按打印姿态复切时应核对孔道、悬空边、薄筋、支撑可达性和层线。标称极限处小腿到 F01 固定座有 1.088 mm 名义间隙，大小腿间约 0.95 mm，需特别关注成型、安装误差和负载变形。

[双膝修改与有限元核验](knee/README.md)

![双膝截面](knee/knee.png)

基于 [Pollen Robotics MicroDuck](https://github.com/pollen-robotics/microduck_rl) 的 SM30BL 改制模型，衍生模型按 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) 共享，见 licenses。
''')
 bundle(F)
 tiny=D/'P6I_shins'
 for a in ('left_shin','right_shin'):copy(F/f'print/{a}.stl',tiny/f'{a}.stl')
 for f in (F/'licenses').glob('*'):copy(f,tiny/'licenses'/f.name)
 copy(F/'knee/knee.png',tiny/'knee.png')
 (tiny/'README.md').write_text('''# P6I 小腿替换件

仅供上一版 MicroDuck_SM30BL_fit 配套。左右各 1 件，单位 mm。文件采用试算打印朝向，0.4 mm 喷嘴，0.2 mm 层高，5 道壁线，顶底各 4 层，35% 网格填充，50° 全域支撑和 10 圈外沿。切片净重约 28.25 与 28.24 g。

仅做局部试配。最大屈角处注意髋部 F01 固定座有约 1.09 mm 名义间隙，大小腿间约 0.95 mm，尚未验证打印偏差、带载变形和层间强度。

![两处让位截面](knee.png)

左膝设计行程为 −86° 至 +50°，右膝为 −50° 至 +86°。本包只放左右下肢的替换小腿，其他零件使用 vol3 试配版。请勿直接上电试起身。未完成实机止挡、冲击、层间强度或热测试。

基于 [Pollen Robotics MicroDuck](https://github.com/pollen-robotics/microduck_rl) 改制。模型沿用 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/)。
''')
 bundle(tiny)
def simpack():
 for f in (D/'verify').glob('*.json'):copy(f,H/'checks/validated'/f.name)
 for f in (D/'torque').glob('*.py'):
  if f.name in ['analyze.py','steps.py','plot.py']:copy(f,H/'tools'/f.name)
 doc=H/'checks/knee/README.md';doc.parent.mkdir(exist_ok=True)
 doc.write_text((D/'knee/README.md').read_text().replace('本目录 print','配套 P6I_FDM 的 print').replace('cad 下文件','原工作区的 cad 下文件'))
 for f in (D/'knee').glob('*.json'):copy(f,H/'checks/knee'/f.name)
 copy(D/'knee/knee.png',H/'checks/knee/knee.png')
 copy(D/'verify/README.md',H/'checks/validated/README.md')
 copy(F/'打印件清单.csv',H/'data/打印件清单.csv')
 copy(F/'knee/knee.png',H/'data/knee.png')
 (H/'tools/sensitivity.py').write_text((D/'sensitivity.py').read_text().replace('from prepare import *','from pathlib import Path\nH=Path(__file__).resolve().parent.parent').replace('from run import cases,one,Pool','from run import cases,one,Pool,save'))
 copy(D/'getups.mp4',H/'video/getups.mp4');copy(D/'derating.mp4',H/'video/derating.mp4')
 copy(D/'knee_support.mp4',H/'video/knee_support.mp4')
 (H/'tools/trajectory.py').write_text((D/'trajectory.py').read_text().replace('from prepare import *','from pathlib import Path\nimport json,hashlib\nH=Path(__file__).resolve().parent.parent\nread=lambda p:json.loads(p.read_text())\nsha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()'))
 def skip(f,r):
  if str(r).startswith(('P6/simulation/assets/P6G/','P6/simulation/assets/P6H/')):return True
  if r.parts[0]=='out':
   if str(r)in ('out/derate_new/prone_95.npz','out/derate_new/prone_98.npz','out/sensitivity_new/prone.npz'):return False
   return f.suffix=='.npz' and r.parts[1]!='nominal_new' 
  return f.suffix=='.log' and r.parts[0]!='rl'
 bundle(H,skip)
if __name__=='__main__':
 import sys
 if 'sim' in sys.argv:simpack()
 else:fdmpack()
