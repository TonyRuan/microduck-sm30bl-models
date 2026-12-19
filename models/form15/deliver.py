from kit import *
import zipfile,re,tempfile,subprocess
G=K/'guide'
s=(W.parent/'README.md').read_text()
s=s[s.index('## 原装配表相关步骤'):].split('在完整项')[0]
s=s.replace('## 原装配表相关步骤','## 踝部和小腿').replace('；','，')
notice="""# 试装说明 · Simple15

只使用本包 print 目录的打印坐标 STL，mm。数量、壁厚与填充按 [清单](../打印件清单.csv)。已打印过 agile_hardware/kit 轻量 15 轴版的用户只换 left_shin、right_shin、head_L、head_R 各一件。前期加齿轮、支撑弓、腹轨、弹性带或轻头版本不能混装。全套图纸供评估，首轮先试配。

1. 确认实物型号、耳孔、舵盘中心螺纹、出线与舵机零位。小腿按 0.2 mm 层高、0.4 mm 线宽、5 墙、顶底各 4 层、35% 网格，头壳按 2 墙、顶底各 3 层、12% 网格。头壳为斜置候选，复核首层附着、支撑可拆与孔壁。材料预算按 PETG 1.27 g/cm³。支撑和 brim 不计净重。
2. 优先断电干装单侧膝、踝和脚。见 [单轴模组](module.md)、[装配顺序](../装配顺序参考.csv)、[侧向送钉](膝部侧向送钉.csv)。装配表向量为退出方向，装入取反。对接前清除孔口和座面残余，禁止靠强拧螺钉克服错位。检查另一侧支撑轴、轴承、隔套、线束和自由转动，再复核双髋。必要时先保留原件做比对。
3. [双髋图解](hips.md) 沿用原接口示意。旧版的装入路径有一处名义余量约 0.19 mm，髋偏航极限附近仍有插头、板件或舵盘与腰梁相交的原有风险。不要把舵机标称全行程当作整机安全动作范围。真实线束与紧固件头部尺寸均需确认。
4. 头壳按顺序 35–37，先张嘴 20°，右壳、左壳、回零、装面板。新增圆唇在装入扫掠中与下喙相距至少 26.86 mm，闭喙后面板至圆唇约 0.716 mm。下喙单轴扫角与新增部分最近约 1.10 mm。只检查新增部分。[头部插装](../evidence/head/insertion.json) · [喙端截面](../evidence/head/lips.png)
5. 先做有承托的低速、逐级接触试验，测壳体挠度、回弹、偏载和两侧高度差。下喙必须闭合，避免活动喙及眉尖先接触。前趴筛选中的喙端合力约 14–15 N。这是计算需求，没有证明壳体能承受这个力。不得直接让成机跌落或用头部承受冲击。

"""
s=notice+s+"""
## 复核范围

- 旧加强版在膝踝组合退出约 0.7 mm 时即撞到固定座，已从交付 STL 中排除。新件让出装配扫掠空间并在外侧加筋。[旧件结果](../evidence/rejected_path.json) · [最终插装及工具](../evidence/structure/path.json) · [刚度](../evidence/structure/review.json)
- 最终模型跨运动组件筛查包括 1001 帧步态、各 201 个下蹲和点头相位、11 个前趴角度和 65 个支撑姿态，未报告相交。另对头颈五轴独立扫描 505 点。2160 个偏极端的组合中仍有 835 个相交，均可在基准机复现。颈根 −10° 下的 896 个头俯仰与喙角组合仍有 21 个原有冲突。不得把独立轴极限简单组合；运动件内预定配合、线束、打印偏差、连续扫掠和跌落冲击尚未完整验证。[动作](../evidence/simple_fcl.json) · [极限](../evidence/simple_limits.json)
- 孔位及五金数字为名义尺寸，不替代实际手部空间、接线、紧固和实物测量。装配顺序来自同接口基础机，本次重点重查的是更新的小腿和头壳。
"""
(G/'README.md').write_text(s.replace('；','，'))
m=G/'module.md';m.write_text(m.read_text().replace('print/common','print').replace('；','，'))
m=G/'hips.md';m.write_text(m.read_text().replace('；','，'))
for p in (W.parent/'path.json',):copy(p,E/'structure'/p.name)
for p in (D/'chin/stats').glob('*.json'):copy(p,E/'head'/p.name)
for p in (D/'data').glob('simple_*.json'):copy(p,E/p.name)
copy(D/'width/summary.json',E/'screening/shin_options.json')
for p in K.rglob('*.md'):
    for link in re.findall(r'\]\(([^)]+)\)',p.read_text()):
        if not link.startswith(('https:', 'http:','#')) and not (p.parent/link).exists():print('missing link',p,link)
for f in list(P.glob('*.stl')):
    if f.stem.endswith('_shin'):assert sha(f)==sha(W/'print'/f.name)
    if f.stem.startswith('head_')and f.stem in ('head_R','head_L'):assert sha(f)==sha(D/'chin/print'/f.name)
assert len(list(P.glob('*.stl')))==27
a=list(csv.DictReader((K/'打印件清单.csv').open(encoding='utf-8-sig')))
assert len(a)==27 and sum(int(r['15轴数量'])for r in a)==83
for r in a:assert sha(K/r['打印文件'])==r['SHA256']
assert len(list((K/'CAD').glob('*.stl')))==4
for m in ET.parse(S/'simple.xml').findall('asset/mesh'):
    if m.get('name')in ['head_L','head_R','left_shin','right_shin']:assert sha(S/m.get('file'))==sha(K/'CAD'/(m.get('name')+'.stl'))
pack=D/'SM30BL_Simple15.zip'
files=sorted(p for p in K.rglob('*') if p.is_file()and '__pycache__'not in p.parts and p.name!='SHA256SUMS'and not p.name.startswith('.'))
(K/'SHA256SUMS').write_text(''.join(sha(p)+'  '+p.relative_to(K).as_posix()+'\n'for p in files))
with zipfile.ZipFile(pack,'w',zipfile.ZIP_DEFLATED,compresslevel=5)as z:
    for p in files+[K/'SHA256SUMS']:z.write(p,p.relative_to(D).as_posix())
with zipfile.ZipFile(pack)as z,tempfile.TemporaryDirectory()as tmp:
    assert not z.testzip()
    z.extractall(tmp)
    for p in files:assert sha(p)==sha(Path(tmp)/p.relative_to(D))
    print('files',len(files),'bytes',pack.stat().st_size,flush=True)
    py='/tmp/microduck-rl-env/bin/python'
    subprocess.run([py,'-B',str(Path(tmp)/'Simple15/simulation/duck_env.py')],cwd=tmp,check=True)
    subprocess.run([py,'-B',str(Path(tmp)/'Simple15/simulation/recheck.py')],cwd=tmp,check=True)
print('PASS')
