"""Bundle each comparison scene with its original unmodified STL assets, using content-based paths."""
from pathlib import Path
import sys,hashlib,shutil,xml.etree.ElementTree as ET
import mujoco as mj,numpy as np,gymnasium as gym
root=Path(__file__).resolve().parent
kit=root.parent/'agile_hardware/kit'
dst=root/'portable'
(dst/'assets').mkdir(exist_ok=True,parents=True)
shutil.copytree(kit/'licenses',root/'licenses',dirs_exist_ok=True)
variants=['rocker','rockdirect','direct','knee','full','skid','reducer','all15']
for var in variants:
    src=(kit.parent/'model' if var=='full' else root/'models')/(var+'.xml')
    doc=ET.parse(src)
    for node in doc.iter():
        path=node.get('file')
        if not path: continue
        srcfile=(src.parent/path).resolve()
        buf=srcfile.read_bytes()
        prefix=hashlib.sha256(buf).hexdigest()[:12]
        name=Path('assets')/(prefix+'_'+srcfile.name)
        (dst/name).write_bytes(buf)
        node.set('file',name.as_posix())
    fn=dst/src.name
    doc.write(fn,encoding='utf8',xml_declaration=True)
    m=mj.MjModel.from_xml_path(str(fn))
    ref=mj.MjModel.from_xml_path(str(src))
    assert m.nu==15
    for key in ('body_mass','body_inertia','actuator_forcerange','mesh_vert','key_qpos','key_ctrl'):
        np.testing.assert_array_equal(getattr(m,key),getattr(ref,key))
    print(var,m.body_mass.sum(),m.nmesh)
for f in ('reference.py','limits.json','full_control.json'):
    shutil.copyfile(kit/'simulation'/f,dst/f)
s=(kit/'simulation'/'duck_env.py').read_text()
s=s.replace("variant='pod'","variant='rocker'").replace("('full','pod')",repr(tuple(variants))).replace("['full','pod']","['rocker']").replace("self.variant+'_control.json'","'full_control.json'").replace("from types import SimpleNamespace\n","")
s=s[:s.index("    def expand")]+s[s.index("    def reset"):]
s=s[:s.index('        if self.n==11:')]+s[s.index('        self.start='):]
s=s[:s.index('        view=')]+s[s.index('        target=self.ref.act'):];s=s.replace('self.ref.act(view)','self.ref.act(d)')
(dst/'duck_env.py').write_text(s)
shutil.copyfile(root/'tests/rocker.npz',dst/'rocker.npz')
(dst/'requirements.txt').write_text(f'mujoco=={mj.__version__}\nnumpy=={np.__version__}\ngymnasium=={gym.__version__}\n')
print(sys.version)
