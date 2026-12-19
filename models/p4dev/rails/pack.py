from models import *
from shutil import copy2,copytree
out=D/'deliver';src=out/'src';src.mkdir(exist_ok=True)
for sub in ['cad','print','checks']:copytree(D/'c'/sub,out/sub,dirs_exist_ok=True)
for f in ['bolts_L.stl','bolts_R.stl']:copy2(D/'c'/f,out/'cad'/f)
for f in ['mass.json','print_mass.json','profile.json']:copy2(D/'c'/f,out/f)
for f in ['fit.json','install.json','trial.json','screen_1.65.json','screen_2.2.json']:copy2(D/'c'/f,out/'checks'/f)
for f in ['elbow.py','bolts.py','screen.py']:copy2(D/f,src/f)
for f in ['requirements.txt','slice.mjs','voxel.py']:copy2(D.parent/'structure/deliver/src'/f,src/f)
z=(D/'base.py').read_text();z=z[:z.index('sys.path')]+z[z.index('from voxel'):z.index('layout=')]+z[z.index('def shape'):]
(src/'base.py').write_text(z.replace(";R=D.parents[1];P=R/'p3dev/MicroDuck_SM30BL_P3'",''))
z=(D/'models.py').read_text().replace("str(R/'p3dev/main/slice.mjs')","str(D/'slice.mjs')").replace("wasm=Path('/tmp/microduck-slicer-cj4j/wasm')","wasm=D/'wasm'")
(src/'models.py').write_text(z)
for row in read(out/'print_mass.json'):
 k=row['key'];assert sha(out/'print'/f'{k}.stl')==row['print_sha256']
 assert sha(out/'cad'/f'{k}.stl')==row['cad_sha256']
 assert not read(out/'checks'/f'{k}.json')['skips']
assert not read(out/'checks/fit.json')and not any(a['hits']for a in read(out/'checks/install.json').values())
