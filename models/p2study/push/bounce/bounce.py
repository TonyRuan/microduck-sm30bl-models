from pathlib import Path
import xml.etree.ElementTree as ET
import os,numpy as np,sys,json
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D.parent))
from ballistic import S,G,CAP,NOLOAD,DEG,mj
from pulse import profile
B10=D.parents[1]/'core/models/b10.xml'
def build(xml,k=2150.,damp=4.,travel=20.,weight=16.,bracket=12.,filename=None,dt=.001):
 tree=ET.parse(xml);root=tree.getroot()
 for mesh in root.findall('asset/mesh'):mesh.set('file',str((xml.parent/mesh.get('file')).resolve()))
 key=root.find('.//key');q=np.fromstring(key.get('qpos'),sep=' ');q[2]+=(travel+4)*.001
 q=np.insert(q,[12,22],[0.,0.]);key.set('qpos',' '.join(map(str,q)));root.find('option').set('timestep',str(dt))
 for side in ['left','right']:
  b=root.find(f'.//body[@name="{side}_ankle_link"]')
  parent=b.find('inertial');mass=float(parent.get('mass'));parent.set('mass',str(mass+bracket*.001));parent.set('fullinertia',' '.join(map(str,np.fromstring(parent.get('fullinertia'),sep=' ')*(1+bracket*.001/mass))))
  sole=b.find('site');pos=np.fromstring(sole.get('pos'),sep=' ');pos[2]-=(travel+4)*.001
  strv=lambda a:' '.join(map(str,a));center=pos+[0,0,.0015]
  n=ET.SubElement(b,'body',name=side+'_shoe',pos=strv(center))
  ET.SubElement(n,'joint',name=side+'_slider',type='slide',axis='0 0 1',damping=str(damp),stiffness=str(k),range=f'0 {travel*.001}',springref='0',solreflimit='.002 1',solimplimit='.95 .995 .0002')
  shape=np.array([.080,.053,.003]);I=(shape@shape-shape**2)*(weight*.001/12)
  ET.SubElement(n,'inertial',pos='0 0 0',mass=str(weight*.001),diaginertia=strv(I))
  ET.SubElement(n,'geom',name=side+'_plate',type='box',size=strv(shape*.5),rgba='.1 .2 .2 1',contype='0',conaffinity='0')
  for obj in list(b):
   if not obj.get('name','').startswith(side+'_sole'):continue
   v=np.fromstring(obj.get('pos'),sep=' ');v[2]-=(travel+4)*.001
   obj.set('pos',strv(v-center));b.remove(obj);n.append(obj)
 if filename:tree.write(filename,encoding='utf-8',xml_declaration=True)
 return mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
class Rig:
 def __init__(self,m,settle=1.5):
  self.m=m;d=self.d=mj.MjData(m)
  mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
  self.r=np.ones(15);self.sid=m.jnt_qposadr[m.actuator_trnid[:,0]];self.vid=m.jnt_dofadr[m.actuator_trnid[:,0]]
  self.slides=np.array([m.joint(side+'_slider').qposadr[0]for side in ['left','right']]) if m.nq==24 else np.empty(0,dtype=int)
  self.neutral=d.qpos[self.sid]; self.ctrl=d.ctrl.copy();self.bounds=np.deg2rad(list(json.loads((S/'bounds.json').read_text()).values()))
  self.up=d.xmat[1].reshape(3,3)[:,2].copy();self.support=np.array([i for i in range(m.ngeom)if m.geom(i).name.startswith(('left_sole_','right_sole_'))])
  self.ground=m.geom('ground').id;self.radius=m.geom_size[self.support,0]
  self.dt=m.opt.timestep;self.sub=round(.02/self.dt)
  assert (not len(self.slides))or np.all(d.qpos[self.slides]==0)
  for _ in range(round(settle/self.dt)):self.step()
  mj.mj_forward(m,d);mj.mj_subtreeVel(m,d);self.z0=d.subtree_com[1].copy();self.initSpeed=np.linalg.norm(d.subtree_linvel[1]);self.sag=d.qpos[self.slides].copy()
  self.seed=np.zeros(mj.mj_stateSize(m,mj.mjtState.mjSTATE_INTEGRATION));mj.mj_getState(m,d,self.seed,mj.mjtState.mjSTATE_INTEGRATION)
 def step(self):
  m,d=self.m,self.d
  v=d.qvel[self.vid];b=m.actuator_forcerange
  b[:,1]=np.minimum(CAP,np.maximum(0.,3*CAP*(1.-v/NOLOAD)))
  b[:,0]=-np.minimum(CAP,np.maximum(0.,3*CAP*(1.+v/NOLOAD)))
  mj.mj_step(m,d)
 def run(self,u,exact=False,linear=False,name=None):
  m,d=self.m,self.d;dt=self.dt
  mj.mj_setState(m,d,self.seed,mj.mjtState.mjSTATE_INTEGRATION)
  if exact:u=np.concatenate([u,np.tile(self.ctrl,(75,1))])
  cmd=np.repeat(u,self.sub,axis=0)
  if linear:
   dU=np.diff(np.vstack([self.ctrl,u]),axis=0);cmd-=np.repeat(dU,self.sub,axis=0)*np.tile(np.arange(self.sub-1,-1,-1)/self.sub,len(u))[:,None]
  N=len(cmd);q=np.empty((N,m.nq));vel=np.empty((N,15));tau=np.empty((N,15));P=np.empty((N,7));tilt=np.empty(N)
  feet=0;contact=np.zeros(N,dtype=bool)
  for i in range(N):
   d.ctrl[:]=cmd[i];q[i]=d.qpos;vel[i]=d.qvel[self.vid]
   self.step();mj.mj_subtreeVel(m,d);tau[i]=d.actuator_force
   P[i,:3]=d.subtree_com[1]-self.z0;P[i,3:6]=d.subtree_linvel[1]
   P[i,6]=np.min(d.geom_xpos[self.support,2]-self.radius)
   tilt[i]=self.up@d.xmat[1].reshape(3,3)[:,2]
   if d.ncon:
    contact[i]=True
    if exact:
     for c in d.contact:
      if self.ground not in c.geom or not any(j in self.support for j in c.geom):feet+=1
  if name:np.savez_compressed(D/(name+'.npz'),u=u,q=q,p=P,tau=tau,tilt=tilt,vel=vel,contact=contact)
  air=(P[:,6]>0)&~contact
  events=[]
  for j,l in np.flatnonzero(np.diff(np.r_[False,air,False].astype(int))).reshape(-1,2):
   if j==0 or l>=N or (l-j)*dt<.002:continue
   z=P[j:l,2];vz=P[j,5];rise=1000*(max(z)-z[0]);lift=np.max(P[j:l,6])*1000
   t=np.arange(l-j)*dt
   err=1000*max(abs(z-z[0]-vz*t+G*t*(t+dt)*.5))
   events.append(dict(start_ms=round(j*dt*1000,3),flight_ms=round((l-j)*dt*1000,3),takeoff_m_s=vz,rise_mm=rise,clearance_mm=lift,apex_vs_stand_mm=1000*max(z),fit_mm=err))
  best=max(events,key=lambda e:e['rise_mm']+.015*e['flight_ms'],default=dict(rise_mm=0,clearance_mm=0,flight_ms=0,takeoff_m_s=0))
  angle=np.arccos(np.clip(tilt,-1.,1.));xy=np.linalg.norm(P[:,:2],axis=1)
  vsm=np.abs(vel);pos=tau*vel>0;peak=np.max(vsm);modes=np.max(np.maximum(q[:,self.sid]-self.bounds[:,1],self.bounds[:,0]-q[:,self.sid]),axis=0)
  out=max(modes.max(),0)
  quality=6*best['rise_mm']+1.6*min(best['clearance_mm'],8)+.12*best['flight_ms']+15*max(best['takeoff_m_s'],0)+8*np.max(P[:,5])
  quality-= .1*np.max(xy)*1000+200*max(max(angle)-.10,0)+300*max(angle[-1]-.025,0)+400*out+25*max(peak-NOLOAD,0)+8*np.linalg.norm(P[-1,3:6])
  result=dict(kg=m.body_mass.sum(),score=quality,drift_mm=1000*xy.max(),end_mm=1000*xy[-1],max_tilt_deg=max(angle)/DEG,end_tilt_deg=angle[-1]/DEG,end_v_m_s=np.linalg.norm(P[-1,3:6]),out_deg=out/DEG,speed_rad_s=peak,drive_speed_rad_s=np.max(vsm[pos]),other_contacts=feet,jump=best,n_flights=len(events),events=events,sag_mm=self.sag*1e3,initial_v_m_s=self.initSpeed)
  if len(self.slides):
   Q=q[:,self.slides];h=m.jnt_range[m.joint('left_slider').id,1];k=m.joint('left_slider').stiffness[0]
   result.update(min_mm=Q.min()*1000,max_mm=Q.max()*1000,stroke_mm=h*1000,initial_j=.5*k*(self.sag@self.sag),max_j=.5*k*(Q**2).sum(axis=1).max())
   result['score']-=35*max(0.,(Q.max()-h)*1e3)+35*max(0.,(-Q.min()-.0003)*1e3)
  if exact:result['sat_ms']=np.sum(abs(tau)>=CAP-1.e-6,axis=0)*dt*1000
  if name:(D/(name+'.json')).write_text(json.dumps(result,indent=2,default=lambda x:x.tolist())+'\n')
  return result
if __name__=='__main__':
 import multiprocessing as mp
 def scan(job):
  k,c,h=job
  t=Rig(build(B10,k,c,h))
  res=[]
  for f in ['final','repeat','p240','finalspring','spring']:
   x=np.load(D.parent/(f+'.npz'))['x'];u=profile(t,x,240);r=t.run(u)
   res.append((r['score'],f,r))
  print(job,*[round(z[0],1) for z in res],max(res)[2]['jump'],flush=True)
  return (job,max(res))
 mp.set_start_method('fork')
 with mp.Pool(3)as pool:out=pool.map(scan,[(k,c,h)for k,h in [(1250,28),(1500,24),(1850,22),(2150,20),(2700,18),(3400,15),(4400,12),(5400,10)]for c in [2.,6.,12.]])
 (D/'scan.json').write_text(json.dumps(out,indent=2,default=lambda x:x.tolist())+'\n')
