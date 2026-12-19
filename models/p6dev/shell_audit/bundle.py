from metrics_shell import *
import zipfile,hashlib,shutil
from io import BytesIO
from PIL import Image
import re,base64
DOC="""# MicroDuck SM30BL 左右头壳 · 独立试算

请先打开 index.html，可切换五个视角和六个投影面，并拖动显示第 1 到 51 轮单元密度。另附 review.md 与 compare.png。已修复左后误切，整机 P6G 的打印件、质量与碰撞模型没有改写。请勿直接把试算壳当成已验证的装机替换件。 

本包中的两片 STL 仅供检查试算件，单位毫米，保持原向和 100% 比例。采用 P6G 同一 PETG 切片配置。双侧均需检查通风、防护、走线与支撑，未通过实物验证，也未随整机重新训练。坐标及实验限制见报告。供工程复核，不能证明全局最优。

基于 Pollen Robotics MicroDuck（https://github.com/pollen-robotics/microduck_rl）改制，已修改安装适配、减薄、补孔和拓扑开窗。衍生模型采用 CC BY-NC-SA 4.0（https://creativecommons.org/licenses/by-nc-sa/4.0/），许可见 licenses。
"""
research="""# 头壳材料分布与历史开孔复核

本包收录历史对照、底模、开孔前后实体与多轮求解记录。中间 STL 和 cad 文件夹按整机坐标保存，不能整目录打印。独立的 Shell_Trial 包提供试算件及使用限制。总览见 index.html 和 review.md。

## 分组

- L.npz、R.npz 保存上次掩模，measure.py 和 survey.py 从旧项目复算。上次的密度与迭代记录附于参考目录 topo/head/v59。
- A 只改保护范围。U 撤销五条长槽。B 再恢复官方两排格栅。C 仅左壳，额外修复历史误切。右侧最终解取 B。每组的 field 文件都有原始 xyz、逐轮 rho 和 fixed 掩模。每个网格的单元数量不同，对照时需按 xyz 匹配。
- trial296 为最终试算，96 为 0.96 提取阈值，2 为左后修复面增加制造避让。trial296 右侧沿用 trial196 相同实体。slice 文件是同参数切片输出。试算用的 0.96 属于材料分配场轮廓阈值，与填充率无关。
- baseline 直接对 P6G 本机装配网格重新求解。test 文件的 q 为当次实体柔度，p6g 为历史 v59_73 网格值。报告严格使用 baseline 的 q 除以 trial296 的 q，结果见 numbers.json。因三角网格对位和体素采样，旧网格与本机网格并非逐点相等。每组工况顺序为喙端、额顶、前角、前侧、后侧和头顶。 
- lower 与 rear 分别保存原生底板开槽和左后误切的局部分析。每片试算件的 STL 为打印坐标，cad 为装配坐标。sweep.json 的编号 9 表示同刚体，8、10、7 分别对应横滚、开喙和偏航与横滚联动。样本只检查列出的运动副。

## 在原项目副本复算

本包作为原项目的研究补充。需要工作区原有的 sources、compact_small、fit_42、agile_hardware、p6dev/P6C、P6B_FDM、head_review、light、topo、alltop 及其历史参考件。依赖 Python 3.12、NumPy、Trimesh、SciPy、Shapely、manifold3d、scikit-image、python-fcl、VTK、Pillow、markdown-it-py、macOS Accelerate 及本地 CuraEngine WASM。编译库和切片引擎未打包。使用副本运行，脚本将更新目录中的同名文件。把 shell_audit 放在 p6dev 下，在 shell_audit 中执行。

1. 用 PYTHONPATH=../topo/head python -B measure.py 获取旧掩模。在 lower 中运行 fill.py，返回 shell_audit 运行 build_stock.py --full、rearfix.py 重建底模。
2. 分别运行 python -B solve.py L A 等，两侧均解 A、U、B，左侧再解 C。使用原项目 topo/head/spd.so，编译方法见上轮研究文件。
3. 运行 python -B extract.py L 296 和 python -B extract.py R 296。再分别运行 python -B score.py L 296、python -B score.py R 296 与 python -B score.py slice 296。复核 baseline 时需要按原脚本调用 bench，若复算需先在副本移开旧的 test 与 slice 记录。
4. 运行 python -B sweep.py trial296、python -B samples.py、python -B metrics_shell.py 获取汇总。重绘使用 views.py trial296、rear/map_trial.py 和 present.py。
"""
def build(name,files,desc):
 k=P/(name+'.zip');archive={'README.md':desc.encode()}
 for f in files:archive[str(f.relative_to(D))]=f.read_bytes()
 for f in (G/'licenses').glob('*'):archive['licenses/'+f.name]=f.read_bytes()
 if name=='Shell_Study':
  for f in sorted(list(H.glob('*.py'))+[H/'mounts.json',H/'spd.cpp']+list((H/'v59').glob('*'))+list((H/'v59_73').glob('*.json'))):
   archive['reference/topo/head/'+str(f.relative_to(H))]=f.read_bytes()
  for f in [P.parent/'agile_hardware/head/build.py',P.parent/'agile_hardware/head/common.py',P.parent/'compact_small/skin/generate.py',P/'alltop/slicecheck.py',P/'alltop/gallery.py']:
   archive['reference/'+str(f.relative_to(P.parent))]=f.read_bytes()
 archive['SHA256SUMS']=''.join(hashlib.sha256(v).hexdigest()+'  '+key+'\n' for key,v in sorted(archive.items())).encode()
 with zipfile.ZipFile(k,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=5)as z:
  for n,b in archive.items():z.writestr(name+'/'+n,b)
 with zipfile.ZipFile(k)as z:
  assert z.testzip()is None
  for n,b in archive.items():assert z.read(name+'/'+n)==b
 print(k.name,len(archive),round(k.stat().st_size/1e6,2),sha(k))
 return sha(k)+'  '+k.name+'\n'
if __name__=='__main__':
 page=(D/'index.html').read_text()
 pics=re.findall('data:image/[^;]+;base64,([a-zA-Z0-9/=+]+)',page)
 assert len(pics)==28
 for i,pic in enumerate(pics):
  im=Image.open(BytesIO(base64.b64decode(pic)));im.load()
  if i>=16:assert im.size==(205,5100)
 for s in 'LR':
  k=f'head_{s}.stl';f=tag/k;a=tr.load(f)
  assert a.is_volume and a.is_watertight and a.body_count==1
  assert sha(f)==read(tag/f'slice{s}.json')['sha256']
 print('verified images, meshes, matching slices')
 common=[D/x for x in ['review.md','compare.png','index.html','numbers.json','samples.json','rear/crown_trial.png','trial296/sweep.json']]
 trial=common+[f for f in tag.glob('*')if f.suffix in ('.stl','.json') and f.name!='sweep.json']
 study=[f for f in sorted(D.rglob('*'))if f.is_file()and f.suffix in ('.py','.npz','.json','.stl','.png','.md','.html','.mjs','.log') and f.relative_to(D).parts[0]in ('lower','rear','A','B','C','U','trial296','baseline','work')]+[f for f in D.glob('*')if f.suffix in ('.py','.npz','.json','.stl','.png','.md','.html')]+[D/'result.log']
 sums=build('Shell_Trial',trial,DOC)+build('Shell_Study',study,research+'\n'+DOC)
 (P/'Shell_SHA256SUMS').write_text(sums)
