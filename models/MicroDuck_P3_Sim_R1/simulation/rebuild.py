"""Replicate rigid-body inertias from measured part masses. Preserve local material distributions."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np,json
D=Path(__file__).resolve().parent
read=lambda p:json.loads(p.read_text())
def vec(x):return ' '.join(map(str,x))
def massprops(items):
 ms=np.array([x['mass_g']for x in items])*1.e-3
 centers=np.array([x['com_cad_mm']for x in items])*1.e-3;c=ms@centers/ms.sum()
 I=sum(w*(np.array(x['unit_inertia_m2'])+np.eye(3)*(t@t)-np.outer(t,t))for w,x,t in zip(ms,items,centers-c))
 assert np.min(np.linalg.eigvalsh(I))>0
 return ms.sum(),c,I[[0,1,2,0,0,1],[0,1,2,1,2,2]]
def change(root,parts,old):
 for b in root.findall('.//body'):
  name=b.get('name');inertia=b.find('inertial')
  prior=[x for x in old if x['body']==name];after=[x for x in parts if x['body']==name]
  mass,com,tensor=massprops(prior)
  np.testing.assert_allclose(mass,float(inertia.get('mass')),rtol=1.e-6)
  np.testing.assert_allclose(tensor,np.fromstring(inertia.get('fullinertia'),sep=' '),rtol=1.e-6,atol=2.e-11)
  if prior==after:continue
  origin=com-np.fromstring(inertia.get('pos'),sep=' ')
  w,c,I=massprops(after);inertia.set('mass',str(w));inertia.set('pos',vec(c-origin));inertia.set('fullinertia',vec(I))
def preload(path):
 import mujoco as mj
 m=mj.MjModel.from_xml_path(str(path));d=mj.MjData(m)
 mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 cm=d.subtree_com[1];ext=np.zeros(m.nv)
 y=np.array([d.site(s+'_sole').xpos[1] for s in ('left','right')])+np.array([-1,1])*.0097
 w=(cm[1]-y[1])/(y[0]-y[1]);assert 0<w<1
 for s,v,yi in zip(('left','right'),[w,1-w],y):
  mj.mj_applyFT(m,d,-m.opt.gravity*m.body_mass.sum()*v,np.zeros(3),np.array([cm[0],yi,0.]),m.body(s+'_ankle_link').id,ext)
 hold=(d.qfrc_bias-d.qfrc_spring-ext)[6:]
 xml=ET.parse(path);xml.find('.//key').set('ctrl',vec(d.qpos[7:]+hold.round(5)/m.actuator_gainprm[:,0]));xml.write(path,encoding='utf-8',xml_declaration=True)
 print(path.name,m.body_mass.sum(),cm,hold[:5],d.ncon)
if __name__=='__main__':
 import argparse,copy
 p=argparse.ArgumentParser();p.add_argument('input',type=Path);p.add_argument('output',help='New XML filename within the simulation folder')
 args=p.parse_args();dest=D/args.output
 assert dest.resolve().parent==D and dest.suffix=='.xml' and not dest.exists()
 old=read(D.parent/'checks/mass.json');new=copy.deepcopy(old);data=read(args.input)
 for k,v in data.items():
  items=[a for a in new if a['key']==k]
  if not items: raise ValueError(k)
  f=float(v)/sum(a['mass_g']for a in items)
  if not 0<f<5: raise ValueError(k)
  for a in items:a['mass_g']*=f
 base=ET.parse(D/'balance.xml');change(base,new,old);base.write(dest,encoding='utf-8',xml_declaration=True);preload(dest)
