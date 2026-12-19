"""Assemble only released parts, results and documentation. Check all files after extraction."""
from pathlib import Path
import csv,json,hashlib,shutil,tempfile,re,subprocess,sys,zipfile
R=Path(__file__).resolve().parents[1]
P=R/'print';T=R/'training';D=R/'delivery';D.mkdir(exist_ok=True)
def read(p):return json.loads(p.read_text())
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def links(p):
    for url in re.findall(r'\]\(([^)]+)\)',p.read_text()):
        if '://' not in url and not url.startswith('#'):
            assert (p.parent/url.split('#')[0]).exists(),(p,url)
def files(p):return [x for x in p.rglob('*') if x.is_file() and not any(c.startswith('.') or c=='__pycache__' for c in x.parts)]
def matches(pattern):return [x for x in R.glob(pattern) if x.is_file() and not x.name.startswith('.')]
mesh=read(P/'audit/mesh.json')
assert len(mesh)==33 and sum(i['installed'] for i in mesh)==86
for r in mesh:
    path=P/r['file']
    assert digest(path)==r['sha256']
    if r['installed']:
        assert digest(T/'model/assets'/path.name)==r['source_mesh_sha256']
for x in (R/'first_fit').rglob('*.stl'):
    a=list(P.rglob(x.name));assert len(a)==1 and digest(a[0])==digest(x)
for r in read(R/'paths/yaw/geometry.json'):
    assert digest(P/'STL/frame'/(r['name']+'.stl'))==r['print_sha256']
    assert read(R/'paths/yaw'/(r['name']+'_1.05.json'))['file_sha256']==r['cad_sha256']
data=read(R/'checks/all.json');fast=read(R/'checks/all_bolts.json')
assert len(data)==40 and sum(r['poses'] for r in data)==53140 and max(r['peak_mm3'] for r in data)<1e-4
assert len(fast)==144 and all(not r['head'] and not r['shaft'] and not r['driver'] and (not r['long_approach'] or r['side']) for r in fast)
assert len(read(R/'assembly/parts.json'))==161
assert len(read(R/'assembly/paths.json'))==41
assert abs(read(R/'assembly/dimensions.json')['fit_42']['mass_kg']-read(T/'results/verified.json')['mass_kg'])<1.e-8
serial=[]
def package(title,items,start,rl=False):
    f=D/(title+'.zip')
    with zipfile.ZipFile(f,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=5) as z:
        if start:z.writestr(title+'/README.md',start)
        for p in sorted(set(items)):
            z.write(p,Path(title)/p.relative_to(T if rl else R))
    with zipfile.ZipFile(f) as z,tempfile.TemporaryDirectory() as tmp:
        assert z.testzip() is None
        z.extractall(tmp)
        d=Path(tmp)/title
        for m in d.rglob('*.md'):
            if m.name!='UPSTREAM_MODELS.md':links(m)
        if rl:
            subprocess.run([sys.executable,'validate_package.py'],cwd=d,check=True)
            subprocess.run([sys.executable,'-m','control.rl.contract','--out','results/contract_smoke.json'],cwd=d,check=True)
        else:
            for x in (d/'print').rglob('*.stl'):
                assert digest(x)==digest(P/x.relative_to(d/'print'))
            for csvfile in ('双髋试装清单.csv','整机BOM.csv'):
                ff=d/'print'/csvfile
                if not ff.exists():continue
                for row in list(csv.reader(ff.open(encoding='utf-8-sig')))[1:]:
                    if row[0].endswith('打印件'):assert (d/'print'/row[2]).exists()
            count=len(list((d/'print/STL').rglob('*.stl')))
            assert count==(9 if 'Hips' in title else 30)
        print(title,len(z.namelist()),f.stat().st_size,flush=True)
    serial.append(digest(f)+'  '+f.name)
servo=[p for p in files(R/'servo') if p.suffix not in ['.py']]
yaw=matches('paths/yaw/*.json')+matches('paths/yaw/README.md')+matches('paths/yaw/yaw_final.log')+matches('paths/yaw/before_lip/edge_cut.json')+matches('paths/yaw/before_clearance/lip.json')
hip=matches('print/STL/joint/*.stl')+matches('print/STL/frame/*_roll_pitch.stl')+matches('print/STL/frame/*_yaw_roll.stl')+matches('print/STL/frame/trunk.stl')
hip=[x for x in hip if x.name!='head_yaw_roll.stl']
hip+=matches('print/fit/*.stl')+matches('print/双髋试装清单.csv')+files(T/'licenses')+servo+yaw
for f in ['assembly/hips.md','assembly/paths.json','assembly/assembly.mp4','assembly/step_17.png','assembly/step_18.png','assembly/step_31.png']:hip.append(R/f)
package('SM30BL_Hips',hip,"""# SM30BL · 双髋首件

请先读[双髋试装图解](assembly/hips.md)，再看[数量和五金清单](print/双髋试装清单.csv)。四种数量列任选其一，不累加。只打印 print/STL 文件夹中的安装件。print/fit 下是可选量规和试片。演示视频前 35 秒为双髋，后段供整机装配参考。此包是整机中的子集。先从单侧 2 颗舵机、10 件打印件开始。

[单轴图解](servo/README.md) · [视频](assembly/assembly.mp4) · [偏航桥强度局限](paths/yaw/README.md)
""")
extra=['all','all_bolts','inserts','static_extended','internal_pairs','clearance','extremes']
records=[R/'checks'/(k+'.json') for k in extra]+matches('checks/stiffness/*.json')
for sub in ['head','face','shell']:records+=matches('paths/'+sub+'/*.json')+matches('paths/'+sub+'/*.md')
records+=matches('revisions/*.json')+files(R/'hardware')+matches('print/audit/*_slices.json')
records+=[P/'audit'/(k+'.json') for k in ['mesh','core','thickness','final_covers','bolt_access']]
complete=hip+records+files(P/'STL')+matches('print/*.csv')+[P/'README.md',P/'unit_mass_g.json']+files(R/'assembly')
package('SM30BL_Assembly',complete,"""# MicroDuck 42.3 cm · SM30BL 装配版

[先看打印说明](print/README.md) · [双髋首件](assembly/hips.md) · [整机顺序](print/接口装配次序.csv) · [整机 BOM](print/整机BOM.csv) · [装配演示](assembly/assembly.mp4) · [三维总装](assembly/SM30BL.glb)

仅以 print/STL 为摆盘目录。print/fit 三种试件不计入 86 件。两桥、活动叉、脚和外壳请使用同一版。名义装入检查覆盖 40 段，仍需用实件检验粘合、螺钉、插头和承载变形。先试双髋，尤其右侧腰梁间隙与偏航桥刚度。模型按 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) 共享，改编自 Pollen Robotics 的 MicroDuck。

[逐件尺寸](print/打印复核.csv) · [改件用料](print/改件对照.csv) · [全路径复测](print/合拢检查.csv) · [刚度对照](paths/yaw/README.md) · [五金估重](hardware/README.md)。检查报告中的脚本和源文件路径用于完整工作区追溯。此压缩包用于查看、打印和装配。
""")
package('SM30BL_RL',files(T),None,True)
(D/'SHA256SUMS.txt').write_text('\n'.join(serial)+'\n')
