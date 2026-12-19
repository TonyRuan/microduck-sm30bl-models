"""P3 flat-ground model. Keeps the original feet, mass and explicit self pairs."""
from pathlib import Path
import os
import xml.etree.ElementTree as ET
D=Path(__file__).resolve().parent
DEFAULT=D.parent/'simulation'/'balance.xml'
def _xml(xml=None,dt=.001,tau=.0035,target=None,head_guard=False):
 p=Path(xml or DEFAULT).resolve();t=ET.parse(p)
 if p.parent!=target:
  t.find('compiler').set('meshdir',str(p.parent)if target is None else os.path.relpath(p.parent,target))
 t.find('option').set('timestep',str(float(dt)))
 meshes=ET.parse(D/'floor_meshes.xml').getroot()
 bodies={b.get('name'):b for b in t.findall('.//body')}
 if set(bodies)!={m.get('name')[6:]for m in meshes}:raise ValueError('Expected original P3 rigid links')
 for z in t.findall('.//body/geom[@class="proxy"]'):
  if z.get('name')not in ['left_foot_shell','right_foot_shell']:
   z.set('contype','0');z.set('conaffinity','0')
 for mesh in meshes:
  name=mesh.get('name');link=bodies[name[6:]]
  t.find('asset').append(mesh)
  ET.SubElement(link,'geom',name=name,type='mesh',mesh=name,density='0',priority='1',solref=str(float(tau))+' 1',solimp='.96 .995 .001',**{'class':'proxy'})
 if head_guard:
  pairs=[z for z in t.findall('.//contact/pair')if any(z.get(k,'').startswith('local_mouth_REF_SM30BL_horn')for k in ('geom1','geom2'))]
  if len(pairs)!=299:raise ValueError('Expected the P3 local contact pairs')
  for z in pairs:
   z.set('margin','.0003');z.set('solref','.003 1')
 return t
def model(xml=None,dt=.001,tau=.0035,head_guard=False):
 import mujoco as mj
 root=_xml(xml,dt,tau,head_guard=head_guard).getroot()
 return mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
def write_model(path,xml=None,dt=.001,tau=.0035,head_guard=False):
 target=Path(path).resolve()
 if target==Path(xml or DEFAULT).resolve():raise ValueError('Use a new XML filename')
 t=_xml(xml,dt,tau,target.parent,head_guard);ET.indent(t)
 t.write(target,encoding='utf-8',xml_declaration=True)
 return target
if __name__=='__main__':
 import argparse
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path)
 p.add_argument('--xml',type=Path,default=DEFAULT);p.add_argument('--dt',type=float,default=.001);p.add_argument('--tau',type=float,default=.0035)
 p.add_argument('--head-guard',action='store_true')
 a=p.parse_args();print(write_model(a.output,a.xml,a.dt,a.tau,a.head_guard))
