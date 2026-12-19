from common import *
import numpy as np,xml.etree.ElementTree as ET
p=T/'training/model/parameters.json'
params=read(p)
def pathcase(case):return S/(case+'.xml')
def create():
 import trimesh as tm
 mass=read(A/'model/full.json')
 new={k:read(E/(k+'.json')) for k in ['trunk','left_foot','right_foot','left_shin','right_shin','left_roll_pitch','right_roll_pitch','head_yaw_roll']}
 new.update({v['name']:v for v in read(F/'chin/properties.json')['parts']if not v['name'].startswith('removed')})
 weights={}
 for k in list(num)+gauge:
  r=read(E/'slicing'/(k+'.json'))
  assert r['sha256']==sha(out(k)) and not r['skips'],k
  weights[k]=r['mass']
 for a in mass:
  if a['sliced']:
   k=a['key'];a['mass_g']=weights[k]
   if k in new:
    for tag in ['com_cad_mm','unit_inertia_m2']:a[tag]=new[k][tag]
 for side in ('left','right'):
  k=side+'_foot'
  orig=tm.load(D/'cad'/(k+'.stl'))
  anchor=np.array(params['joints'][side+'_ankle']['anchor_CAD_mm'])
  cut=orig.slice_plane([0,0,4],[0,0,1]).convex_hull.apply_translation(-anchor)
  cut.export(D/'cad'/(k+'_shell.stl'))
 write(E/'mass.json',mass)
 for case in ['balance','ready']:
  doc=ET.parse(B/'simulation'/(case+'.xml'))
  doc.getroot().set('model','MicroDuck_SM30BL_P1_'+case)
  for b in doc.findall('.//body'):
   if b.find('inertial') is None:continue
   key=b.get('name')
   group=[a for a in mass if a['body']==key]
   ms=np.array([a['mass_g']for a in group])*.001
   centers=np.array([a['com_cad_mm']for a in group])*.001
   com=ms@centers/ms.sum()
   J=sum(w*(np.array(a['unit_inertia_m2'])+np.eye(3)*(u@u)-np.outer(u,u))for w,u,a in zip(ms,centers-com,group))
   anchor=np.array(params['joints'][key.removesuffix('_link')]['anchor_CAD_mm'] if key!='torso' else params['neutral_root_cad_mm'])*.001
   inert=b.find('inertial')
   inert.set('mass',str(ms.sum()))
   inert.set('pos',' '.join(map(str,com-anchor)))
   inert.set('fullinertia',' '.join(map(str,J[[0,1,2,0,0,1],[0,1,2,1,2,2]])))
  for a in doc.findall('asset/mesh'):
   fn=D/'cad'/(a.get('name')+'.stl')
   if not fn.exists():fn=B/'simulation'/a.get('file')
   fname='assets/'+a.get('name')+'.stl'
   if case=='balance':copy(fn,S/fname)
   else:assert sha(fn)==sha(S/fname)
   a.set('file',fname)
  doc.write(pathcase(case),encoding='utf-8',xml_declaration=True)
 print('mass',sum(x['mass_g']for x in mass),'print',sum(x['mass_g']for x in mass if x['sliced']))
def trim():
 import mujoco as mj
 for case in ['balance','ready']:
  m=mj.MjModel.from_xml_path(str(pathcase(case)));d=mj.MjData(m)
  mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
  com=d.subtree_com[1];ext=np.zeros(m.nv)
  y=d.site_xpos[[m.site(s+'_sole').id for s in ('left','right')],1]+np.array([-1,1])*.0097
  w=(com[1]-y[1])/(y[0]-y[1])
  for s,v,u in zip(('left','right'),[w,1-w],y):
   mj.mj_applyFT(m,d,-m.opt.gravity*m.body_mass.sum()*v,np.zeros(3),np.array([com[0],u,0.]),m.body(s+'_ankle_link').id,ext)
  hold=(d.qfrc_bias-d.qfrc_spring-ext)[6:];cmd=m.key_qpos[0,7:]+hold.round(5)/m.actuator_gainprm[:,0]
  print(case, m.body_mass.sum(),com,hold.round(4), 'ctrl_delta',np.max(abs(cmd-m.key_ctrl[0])))
  assert max(abs(hold))<.45 and sum(1 for c in d.contact if not any('sole_' in m.geom(i).name for i in c.geom))==0
  doc=ET.parse(pathcase(case));doc.find('.//key').set('ctrl',' '.join(map(str,cmd)))
  doc.write(pathcase(case),encoding='utf-8',xml_declaration=True)
  write(E/(case+'_trim.json'),dict(kg=m.body_mass.sum(),com=com,hold=hold,cop_y=y,pose=m.key_qpos[0],ctrl=cmd,sha=sha(pathcase(case))))
if __name__=='__main__':globals()[sys.argv[1]]()
