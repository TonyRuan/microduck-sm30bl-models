from init import *
src=R/'release15/assembly/illustrate.py';s=src.read_text().replace("D=D0/'guide'","D=D0.parent/'MicroDuck_SM30BL_P3/guide'")
s=s[:s.index("    src=D0.parents")] + """    spec=mj.MjSpec.from_file(str((D.parent/'simulation/balance.xml').resolve()))
""" + s[s.index('    spec.add_texture'):]
s=s.replace('检查脚内壁和驱动板上端，','检查螺钉头部沉入底面，')
(D/'demonstrate.py').write_text(s)
s=(R/'p2study/core/view.py').read_text().replace('from package import *','from init import *\nimport numpy as np\nV=S\nsave=write').replace('P2.glb','P3.glb').replace("if n in [side+'_foot',side+'_shin']:path=str(V/'assets/P2'/(n+'.stl'))","if n==side+'_foot':path=str(V/'assets/P2'/(n+'.stl'))\n  if n==side+'_shin':path=str(V/'assets/P3'/(n+'.stl'))")
s=s.replace("D.parent/'MicroDuck_P2/","D.parent/'MicroDuck_SM30BL_P3/")
s=s.replace('enumerate([pose,updated])','enumerate([read(R/"p2study/core/updated.json"),updated])')
(D/'view.py').write_text(s)
g=(R/'p2study/core/guard.py').read_text().replace('from package import *','from init import *\nimport numpy as np\nV=S\nsave=write').replace("L/'d10_x0'","S/'assets/P3'").replace("L/'m0/cad'","S/'assets/P2'")
g=g[:g.index(' with mp.Pool') if ' with mp.Pool' in g else g.index(' out=dict(map(job')]
g+="""
 for f in ['balance_quick','balance_p2','balance_head']:
  path=E/(f+'.npz')
  if path.exists():jobs.append((f,np.load(path)['qpos'][:,7:]))
 for path in (D/'traces').glob('*.npz'):
  jobs.append((path.stem,np.load(path)['qpos'][::4,7:]))
 out=dict(map(job,jobs))
 save(E/'surface_checks.json',out)
"""
(D/'guard3.py').write_text(g)
for f in ['installation.png','shell_fit.png','module.md','hips.md','shell.md','pictures.md','README.md']:
 src=B1/'guide'/f;target=K/'guide'/f
 if src.suffix=='.png':copy(src,target);continue
 txt=src.read_text().replace('P1','P3')
 if f=='README.md':
  lines=txt.splitlines()
  lines[11]=lines[11].split('此时试装脚掌')[0]+'试装平底脚掌，朝地的一面有四个大沉台。斜跟朝后，脚掌向上滑至 F02，用 4 颗 M3×8 低圆头固定。'
  lines[12]='5. **确认四个头部埋入底面。** 检查孔座贴合、轴承同轴、叉架自由转动、舵盘贴合与线束余量，再在承托下试动。脚掌应与舵机及固定座留有间距。'
  lines[25]=lines[25].split('右侧同理。')[0]+'右侧同理。具体间隙和刚度见[本版复核记录](../hardware/README.md)。'
  lines[47]=lines[47].replace('检查驱动板上端与脚内壁','检查沉台与螺钉头的地面间隙')
  lines[74]='[装入路径复核](合拢检查.csv)按离散姿态核验。第 11 步仅补锁。脚掌为低踝版，双侧小腿均已补强。复核使用对应的 P3 实体。'
  lines[76]=lines[76].replace('checks.json','../hardware/assembly.json')
  txt='\n'.join(lines)+'\n'
 (target).write_text(txt)
x=S/'video.py';x.write_text(x.read_text().replace('P2  /  双踝各内收 10 mm','P3  /  15 轴低踝版'))
