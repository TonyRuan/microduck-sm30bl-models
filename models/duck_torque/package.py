"""Package only the checked simulation and reproducible trainer. Preserve all relative paths."""
from pathlib import Path
import hashlib, zipfile, xml.etree.ElementTree as ET, tempfile, os, subprocess, sys, json
D=Path(__file__).resolve().parent;root=D.parent;run=D/'run';t=root/'fit_42/training'
dest=D/'MicroDuck_SM30BL_Torque_RL.zip'
parts=[D/'README.md',D/'check_motion.py',D/'stance/guard.py',D/'report_data.py',D/'stance/shifted.json',D/'stance/static.csv']
for f in ('walk.py','reference.py','video.py','replay.py','limits.json','reference.json','delay.json','stock.json','policy.zip','pilot/training.json','original.xml','scene.xml'):
    parts.append(run/f)
for model in ('original.xml','scene.xml'):
    for m in ET.parse(run/model).findall('asset/mesh'):parts.append((run/m.get('file')).resolve())
parts.extend((run/'results').glob('*.json'))
parts.extend((run/'results').glob('*.csv'))
for f in ['stock','walk','delay']:
    parts.append(run/'results'/(f+'.npz'))
    if f!='delay':
        for k in ['.mp4','.png']:parts.append(run/'results'/(f+k))
for f in ('control/rl/env.py','control/rl/__init__.py','learning/policy.py','verify_walk.py','model/walk_limits_deg.json','cad_guard/__init__.py','cad_guard/triangles.npz','cad_guard/geometry.json','requirements.txt','requirements-cad.txt','requirements-video.txt','licenses/UPSTREAM_APACHE_2_0.txt','licenses/UPSTREAM_MODELS.md'):
    parts.append(t/f)
parts.append(root/'weight_review/face/check.json')
files={str(p.relative_to(root)):p for p in sorted(set(parts))}
intro='''# MicroDuck SM30BL 低负荷步态实验包

[实验结果、限制与复现步骤](duck_torque/README.md) · [原打印参数版视频](duck_torque/run/results/stock.mp4) · [轻量版视频](duck_torque/run/results/walk.mp4)

请完整解压，保留目录关系。入口是 duck_torque/run/walk.py，fit_42 提供通用仿真依赖。只用于仿真，未实机标定。模型原作 © [Pollen Robotics](https://github.com/pollen-robotics/microduck_rl)。新版本修改了网格、舵机、质量、站姿与控制策略。改编的三维网格按 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) 授权。
'''
with zipfile.ZipFile(dest,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=5) as z:
    lines=[]
    for k,p in files.items():
        data=p.read_bytes()
        z.writestr(k,data);lines.append(hashlib.sha256(data).hexdigest()+'  '+k)
    z.writestr('README.md',intro);z.writestr('SHA256SUMS.txt','\n'.join(lines)+'\n')
with tempfile.TemporaryDirectory() as u:
    with zipfile.ZipFile(dest) as z:
        assert z.testzip() is None
        z.extractall(u)
    u=Path(u)
    for name,p in files.items():assert (u/name).read_bytes()==p.read_bytes()
    cwd=u/'duck_torque/run'
    for spec,name in [(['--stock'],'stock'),([], 'walk'),(['--delay-preset','--lag','10'],'delay')]:
        stdout=subprocess.check_output([sys.executable,'-B','walk.py','--policy','policy.zip','--seconds','20',*spec],cwd=cwd)
        orig=json.loads((cwd/'results'/f'{name}.json').read_text())
        r=json.loads(stdout)
        assert r['seconds']==20 and r['axes']==orig['axes'] and r['dx_m']==orig['dx_m']
        print(name,r['dx_m'],r['dy_m'],flush=True)
    subprocess.run([sys.executable,'-B','walk.py','--stock','--train','--out','test_learn','--steps','128'],cwd=cwd,check=True)
    subprocess.run([sys.executable,'-B','-c',"""import walk, numpy as np
for name in ['scene.xml','original.xml']:
 env=walk.TorqueWalk(scene=name,parameters=('stock.json' if name=='original.xml' else 'reference.json'),cad_guard=True)
 env.reset(seed=10);assert not env.step(np.zeros(15))[2];env.close()
"""],cwd=cwd,check=True)
    print(len(files),'files; verified',dest.stat().st_size)
