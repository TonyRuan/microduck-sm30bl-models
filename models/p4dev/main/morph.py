"""P4 full mass and inertial rebuild in CAD coordinates. Lengths in mm, mass in g."""
from pathlib import Path
import sys, json, os, copy
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
D=Path(__file__).resolve().parent;ROOT=D.parents[1]
S=ROOT/'MicroDuck_P3_Sim_R1';B=ROOT/'p3dev/MicroDuck_SM30BL_P3';V=B/'simulation'
sys.path[:0]=[str(V),str(S)]
from geom import floor
from rebuild import massprops,change,vec,read
from feedback import TrimPolicy
def save(p,z): Path(p).write_text(json.dumps(z,allow_nan=False,ensure_ascii=False,indent=1,default=lambda a:a.tolist())+'\n')
DEG=np.pi/180
ref=np.array([-12.7,-27.9,-36.9,-6.6,-.3])
def box(name,center,size,g,body='torso'):
 c=np.array(size)*.001
 return dict(key=name,name=name,body=body,com_cad_mm=list(center),size=list(size),mass_g=g,unit_inertia_m2=np.diag(((c@c)-c*c)/12).tolist(),sliced=False)
def build(path,batt=235,ctrl=100,stand=ref,dx=0,dz=0,overrides=None,extra=None,guards=False):
 orig=read(B/'checks/mass.json');parts=[copy.deepcopy(x)for x in orig if x['key'] not in ('rear_tray','cargo')]
 boxes=[box('battery',[-65.5+dx,0,170+dz],[40,43,79],batt),box('electronics',[-97+dx,0,170+dz],[16,50,75],ctrl),box('rack',[-73+dx,0,172+dz],[70,63,95],55),box('pads_straps',[-73+dx,0,172+dz],[64,58,90],10)]
 parts+=boxes
 xml=floor._xml(xml=V/'balance.xml',target=path.parent.resolve(),head_guard=True)
 xml.getroot().set('model','MicroDuck_SM30BL_P4')
 body=xml.find('.//body');contact=xml.find('contact')
 for g in list(body.findall('geom')):
  if g.get('name') in ('vis_rear_tray','col_rear_tray'):body.remove(g)
 for p in list(contact):
  if 'col_rear_tray' in list(p.attrib.values()):contact.remove(p)
 for idx,(piece,col) in enumerate(zip(boxes,['.25 .37 .57 1','.18 .37 .26 1','.8 .48 .14 .22'])):
  n=piece['key']; pos=(np.array(piece['com_cad_mm'])-[0,0,180])*.001
  g=ET.SubElement(body,'geom',name=n,type='box',pos=vec(pos),size=vec(np.array(piece['size'])*.0005),contype='2',conaffinity='1',condim='4',solref='.0035 1',priority='1',density='0',rgba=col,group='2')
 if overrides:overrides(xml,parts)
 if extra:extra(xml,parts)
 change(xml,parts,orig)
 ET.indent(xml);xml.write(path,encoding='utf-8',xml_declaration=True)
 m=mj.MjModel.from_xml_path(str(path));d=mj.MjData(m)
 pose(m,d,stand)
 k=xml.find('.//key');k.set('ctrl',vec(m.key_ctrl[0]));k.set('qpos',vec(m.key_qpos[0]))
 xml.write(path,encoding='utf-8',xml_declaration=True)
 save(path.with_suffix('.mass.json'),parts)
 return m
def pose(m,d,stand):
 theta,p,k,n,h=np.array(stand)*DEG
 mj.mj_resetDataKeyframe(m,d,0);q=d.qpos
 q[3:7]=[np.cos(theta/2),0,np.sin(theta/2),0];q[9:14]=[p,k,-theta-p+k,n,h];q[19:22]=-q[9:12]
 q[:3]=[0,0,.29];mj.mj_forward(m,d)
 q[:3]-=np.mean([d.site(s+'_sole').xpos for s in ('left','right')],axis=0)
 mj.mj_forward(m,d)
 cm=d.subtree_com[1];ext=np.zeros(m.nv)
 y=np.array([d.site(s+'_sole').xpos[1] for s in ('left','right')])+np.array([-1,1])*.0097
 w=(cm[1]-y[1])/(y[0]-y[1])
 for s,v,yi in zip(('left','right'),[w,1-w],y):
  mj.mj_applyFT(m,d,-m.opt.gravity*m.body_mass.sum()*v,np.zeros(3),np.array([cm[0],yi,0.]),m.body(s+'_ankle_link').id,ext)
 hold=(d.qfrc_bias-d.qfrc_spring-ext)[6:]
 m.key_qpos[0]=q;m.key_ctrl[0]=q[7:]+hold.round(5)/m.actuator_gainprm[:,0]
 return cm.copy(),hold
if __name__=='__main__':
 m=build(D/'pre.xml')
 d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 print(m.body_mass.sum(),d.qpos[:3],d.site('left_sole').xpos,d.subtree_com[1],m.key_ctrl[0]/DEG)
 mj.mj_step(m,d,nstep=1200);print(d.qpos[:3],d.qvel[:6],d.ncon)
