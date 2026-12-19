"""Pure joint-space equivalent. No hidden change to motor rating. See README for drive assumptions."""
from pathlib import Path
import sys,json,os
import xml.etree.ElementTree as ET
import numpy as np,mujoco as mj
D=Path(__file__).resolve().parent;A=D.parent/'agile_hardware';G=D/'gear';O=D/'models'
sys.path[:0]=[str(D/'knee/sim'),str(D/'beak/sim'),str(A)]
import beakmod, elastic, trim
from elastic import fmt,lump
R=(32/24)**2;rating=.980665
base=A/'model/full.xml'
load=lambda p:json.loads(p.read_text())
def mesh(doc,body,k,path,pos,rgb):
 ET.SubElement(doc.find('asset'),'mesh',name=k,file=str(path.resolve()),scale='.001 .001 .001',maxhullvert='96')
 return ET.SubElement(body,'geom',{'class':'art','name':'vis_'+k,'mesh':k,'pos':fmt(pos),'rgba':rgb+' 1'})
def geom(doc,body,k,typ,pos,size):
 return ET.SubElement(body,'geom',{'class':'proxy','name':'col_'+k,'type':typ,'pos':fmt(pos),'size':fmt(size),'zaxis':'0 1 0'})
def knee(doc,K):
 elastic.apply(doc,K,.023)
 for side in ['left','right']:
  for key in ['thigh','post_A','post_B','arm','collar']:
   n=side+'_'+key;src=D/'knee/cad'/(n+'.stl')
   if key=='thigh':
    doc.find('asset/mesh[@name="'+n+'"]').set('file',str(src))
    continue
   motion=side+('_hip_pitch' if key=='post_A' else '_knee')
   b=doc.find('.//body[@name="'+motion+'_link"]')
   ref=b.find('geom[@name="vis_'+side+('_thigh' if key=='post_A' else '_shin')+'"]')
   mesh(doc,b,'assist_'+n,src,np.fromstring(ref.get('pos'),sep=' '),'.89 .45 .08')
   if key in ('post_A','post_B'):
    v=np.fromstring(b.find('site[@name="'+side+'_knee_eye_'+key[-1]+'"]').get('pos'),sep=' ')
    geom(doc,b,'assist_'+n,'cylinder',v,[.005,.0075])
def train(doc,ratio,eta):
 root=doc.find('.//body[@name="torso"]');neck=doc.find('.//body[@name="neck_pitch_link"]')
 anchor=np.array([52.85902,26.1,218.247952])*.001;ctr=np.array([0,0,.18])
 root.remove(root.find('geom[@name="vis_neck_pitch__F03_drive_cheek"]'))
 doc.find('asset/mesh[@name="neck_front"]').set('file',str(G/'cad/neck_front.stl'))
 props=load(G/'properties.json')
 for k,b,c,color in [('A',root,ctr,'.97 .48 .08'),('D',root,ctr,'.04 .41 .45'),('BC',neck,anchor,'.99 .51 .055')]:
  mesh(doc,b,'train_'+k,G/'cad'/(k+'.stl'),-c,color)
  cen=np.array(props[k]['xyz'])*.001-c
  geom(doc,b,'train_'+k,'cylinder',cen if k=='BC' else np.array([.05285902,.034 if k=='A' else .045,.218247952])-c,
       {'A':[.0156,.0063],'D':[.0204,.0048],'BC':[.0204,.01]}[k])
 # Rigid non-rotating lump for each shell. Correct spin about the pitch axis separately in armature.
 old=load(A/'model/full.json')
 add={root:[],neck:[]}
 for k,b,c in [('A',root,ctr),('D',root,ctr),('BC',neck,anchor),('neck_front',neck,anchor)]:
  add[b].append((.001*props[k]['g'],np.array(props[k]['xyz'])*.001-c))
 for k,b,c in [('neck_pitch__F03_drive_cheek',root,ctr),('neck_front',neck,anchor)]:
  a=next(a for a in old if a['name']==k)
  add[b].append((-.001*a['mass_g'],np.array(a['com_cad_mm'])*.001-c))
 # Added pilot, shaft, bearings, longer hardware, estimated 20 g over prior assembly.
 for b,c,k,g in [(root,ctr,'A',4),(root,ctr,'D',6),(neck,anchor,'BC',10)]:
  add[b].append((g*.001,np.array(props[k]['xyz'])*.001-c))
 for b,v in add.items():lump(b,v)
 j=neck.find('joint');baseI=float(j.get('armature'))
 spin=props['A']['iy']*(1-ratio)**2+props['BC']['iy']*(1+np.sqrt(ratio))**2
 j.set('armature',str(baseI*ratio**2+spin))
 act=doc.find('.//actuator/position[@name="neck_pitch"]')
 cap=rating*ratio*eta;act.set('forcerange',fmt([-cap,cap]))
 # Output angle reference and equivalent closed-loop stiffness. No separate gear DOF in rollout.
 return dict(ratio=ratio,eta=eta,joint_cap=cap,armature=float(j.get('armature')),mass_added_g=1000*sum(w for rows in add.values() for w,_ in rows))
def build(name,assist=False,skid=False,ratio=0,eta=.81,K=380):
 doc=ET.parse(base)
 for a in doc.findall('asset/mesh'):a.set('file',str((base.parent/a.get('file')).resolve()))
 info=dict(assist=assist,skid=skid)
 if assist:knee(doc,K)
 if skid:info['support']=beakmod.apply(doc,O)
 if name.startswith("rock"):
  rail=D/'support/rails'
  p=load(rail/'rail.json');t=doc.find('.//body[@name="torso"]')
  doc.find('asset/mesh[@name="trunk"]').set('file',str(rail/'trunk.stl'))
  lump(t,[(.001*p['solid_delta_g'],np.array(p['com_mm'])*.001-[0,0,.18])])
  x,z,r=p['arc']
  for i,y in enumerate([8,-8]):geom(doc,t,'skid_rail_'+str(i),'cylinder',np.array([x,y,z-180])*.001,[.001*r,.003])
  info['rail']=p
 if ratio:info['drive']=train(doc,ratio,eta)
 for a in doc.findall('asset/mesh'):a.set('file',os.path.relpath(a.get('file'),O))
 fn=O/(name+'.xml');doc.getroot().set('model','SM30BL_'+name)
 ET.indent(doc);doc.write(fn,encoding='utf-8',xml_declaration=True)
 trim.trim(fn)
 m=mj.MjModel.from_xml_path(str(fn))
 assert m.nu==15 and m.nq==22
 ref=mj.MjModel.from_xml_path(str(base))
 np.testing.assert_allclose(ref.jnt_range,m.jnt_range)
 np.testing.assert_allclose(ref.key_qpos,m.key_qpos)
 info.update(kg=m.body_mass.sum(),preload_Nm=((m.key_ctrl[0]-m.key_qpos[0,7:])*m.actuator_gainprm[:,0]).tolist())
 return info
if __name__=='__main__':
 configs={'knee':(True,), 'skid':(False,True),'direct':(True,True),'reducer':(False,False,R),'all15':(True,True,R),'rocker':(True,True,R),'rockdirect':(True,True)}
 info={name:build(name,*cfg)for name,cfg in configs.items()}
 (O/'metadata.json').write_text(json.dumps(info,indent=2))
