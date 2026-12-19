from base import *
from shutil import copy2,copytree
from zipfile import ZipFile,ZIP_DEFLATED
out=D/'deliver';source=out/'src';t=out/'checks'
for sub in (out,source,t):sub.mkdir(exist_ok=True)
copytree(D/'final/checks',t,dirs_exist_ok=True)
for f in ['summary.json']:copy2(D/'final'/f,out/f)
for k in keys:copy2(D/'trial'/f'{k}_opt.json',t/f'{k}_rank.json')
for f in ('fea.py','rate.py'):copy2(D/f,source/f)
for k in keys:copy2(P/'checks/slicing'/f'{k}.json',t/f'{k}_old_slice.json')
copy2(R/'compact_small/frame/voxel.py',source/'voxel.py')
copy2(R/'p3dev/main/slice.mjs',source/'slice.mjs')
save(source/'ports.json',{k:dict(ports=layout[k]['ports'],print_tf=print_tf(k))for k in keys})
top=(D/'base.py').read_text();top=top[:top.index('sys.path')]+top[top.index('from voxel'):top.index('layout=')]+"""layout=read(D/'ports.json')
keys=list(layout)
def source(k):return D/'raw'/f'{k}.stl'
"""+top[top.index('def stock'):top.index('def transform')]+"def print_tf(k):return np.array(layout[k]['print_tf'])\n"+top[top.index('def shape'):]
top=top.replace(";R=D.parents[1];P=R/'p3dev/MicroDuck_SM30BL_P3'",'')
(source/'base.py').write_text(top)
with ZipFile(source/'P3_inputs.zip','w',compression=ZIP_DEFLATED,compresslevel=9)as z:
 for k in keys:z.write(P/f'simulation/assets/{k}.stl',f'{k}.stl')
