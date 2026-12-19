import json, numpy as np,sys,time
from pathlib import Path
import xml.etree.ElementTree as ET
D=Path(__file__).resolve().parent;R=D.parents[1];S=R/'MicroDuck_P3_Sim_R1';B=R/'p3dev/MicroDuck_SM30BL_P3'
for p in [S,S/'simulation',S/'recovery']:sys.path.insert(0,str(p))
from basics import *
from geom.floor import _xml
from rebuild import massprops,vec
from search import make,ref
def rot2(a):return np.array([[np.cos(a),np.sin(a)],[-np.sin(a),np.cos(a)]])
def arc_points(r=.222,gap=.012,h=.047,off=-.02,A=100,H=.11,w=.005,angles=None,**kwargs):
 T=rot2(12.7*DEG)
 t=np.arange(-A,A+.01,5) if angles is None else np.array(angles)
 points=((r-w)*np.c_[np.sin(t*DEG),-np.cos(t*DEG)]+np.array([off,r+gap-.203334]))@T.T
 return points,t
def load(r=.222,gap=.012,h=.047,off=-.02,A=100,H=.114,w=.005,angles=None,mass=.22,savefile=None,new=None,**kwargs):
 if new is None:
  tree=_xml(head_guard=True)
  b=tree.find('.//body[@name="torso"]');inertia=b.find('inertial')
  source=read(B/'checks/mass.json');prior=[x for x in source if x['body']=='torso']
  _,com,_=massprops(prior);origin=com-np.fromstring(inertia.get('pos'),sep=' ')
  after=[x for x in prior if x['key']!='cargo']
  for k,m,pos,size in [('battery',.25,[-.057,0,-.03],[.035,.067,.056]),('controller',.10,[-.054,0,.072],[.044,.05,.018])]:
   n=np.array(size)**2
   after.append(dict(mass_g=m*1000,com_cad_mm=(origin+pos)*1000,unit_inertia_m2=np.diag((n.sum()-n)/12)))
   if k=='battery':ET.SubElement(b,'geom',{'class':'proxy','name':'battery','type':'box','pos':vec(pos),'size':vec(np.array(size)/2)})
 else:
  tree=ET.parse(new);comp=tree.find("compiler");comp.set("meshdir",str((Path(new).parent/comp.get("meshdir",".")).resolve()));b=tree.find('.//body[@name="torso"]');inertia=b.find('inertial')
  I=np.fromstring(inertia.get('fullinertia'),sep=' ');I=np.array([[I[0],I[3],I[4]],[I[3],I[1],I[5]],[I[4],I[5],I[2]]]);mass0=float(inertia.get('mass'))
  after=[dict(mass_g=mass0*1000,com_cad_mm=np.fromstring(inertia.get('pos'),sep=' ')*1000,unit_inertia_m2=I/mass0)];origin=np.zeros(3)
 if r:
  pts,t=arc_points(r,gap,h,off,A,H,w,angles,**kwargs)
  for side in (-1,1):
   P=np.c_[pts[:,0],np.full(len(pts),H*side),pts[:,1]]
   for j,(a,c)in enumerate(zip(P,P[1:])):
    if abs(t[j]+t[j+1])<2*kwargs.get('skip',0):continue
    ET.SubElement(b,'geom',{'class':'proxy','name':f'arc_{side}_{j}','type':'capsule','fromto':vec(np.r_[a,c]),'size':str(w),'priority':'1','rgba':'.8 .5 .2 1','solref':'.003 1'})
    after.append(dict(mass_g=mass*1000/2/(len(t)-1),com_cad_mm=(origin+(a+c)/2)*1000,unit_inertia_m2=np.eye(3)*3e-5))
 ww,c,I=massprops(after);inertia.set('mass',str(ww));inertia.set('pos',vec(c-origin));inertia.set('fullinertia',vec(I))
 if savefile:tree.write(savefile)
 m=mj.MjModel.from_xml_string(ET.tostring(tree.getroot(),encoding='unicode'))
 d=setup(m,'stand');cm=d.subtree_com[1];ext=np.zeros(m.nv)
 y=np.array([d.site(s+'_sole').xpos[1] for s in ('left','right')])+np.array([-1,1])*.0097
 w=(cm[1]-y[1])/(y[0]-y[1])
 for s,v,yi in zip(('left','right'),[w,1-w],y):
  mj.mj_applyFT(m,d,-m.opt.gravity*m.body_mass.sum()*v,np.zeros(3),np.array([cm[0],yi,0.]),m.body(s+'_ankle_link').id,ext)
 hold=(d.qfrc_bias-d.qfrc_spring-ext)[6:]
 m.key_ctrl[0]=d.qpos[7:]+hold.round(5)/m.actuator_gainprm[:,0]
 return m
def init(m,case,extra=0,roll=0,drop=.002):
 d=setup(m,case,extra,roll,drop)
 return d
def angle(d):
 u=rot(d.qpos[3:7]);return np.arctan2(-u[0],u[2])/DEG
def rollout(m,d,u,step=.02,dt=.001,keep=False):
 d.ctrl[:]=u
 if keep:data=[]
 for _ in range(round(step/dt)):
  v=d.qvel[6:];sl=v/(73*2*np.pi/60)
  m.actuator_forcerange[:,0]=-.980665*np.clip((1+sl)*3,.0001,1.)
  m.actuator_forcerange[:,1]=.980665*np.clip((1-sl)*3,.0001,1.)
  if keep:v=v.copy()
  mj.mj_step(m,d)
  if keep:data.append(np.r_[d.qpos,v,d.actuator_force,d.qfrc_constraint[2]])
 if keep:return np.asarray(data)
def trial(m,case,mode='ref',secs=3.8,show=False):
 d=init(m,case)
 inp=d.ctrl.copy();u=inp.copy()
 for i in range(round(secs*50)):
  tar=ref
  if mode=='tuck'and i<28:tar=np.array([-45,19,61,-9,0])
  if mode=='ext'and i<22:tar=np.array([-24,-44,4,11,-22])
  if mode=='raise'and i<28:tar=np.array([-31,-44,-9,9,2])
  u=u+np.clip(make(tar,m)-u,-2.4*DEG,2.4*DEG)
  rollout(m,d,u)
  if show and i%5==0:
   print(i,round(angle(d)),round(d.qpos[2]*1000),round(d.qvel[4],1),np.round(d.qpos[9:14]/DEG,0).astype(int),contacts(m,d)[:4])
 return d
if __name__=='__main__':
 for radius in [.204,.216,.23,.244,.26,.285]:
  m=load(r=radius)
  print('=====radius',radius,m.body_mass.sum())
  for case in ('prone','back','ff','fb','stand'):
   d=trial(m,case,'ref',3.0)
   print(case,describe(m,d),flush=True)
