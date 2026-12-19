from evo7 import *
import evo7 as ev
def register(u,name):
 arr=[]
 m,d=initial();step(m,d,2000)
 contact=classify(m);buf=np.zeros(6);head=np.zeros(m.ngeom,dtype=bool)
 for j in range(m.ngeom):head[j]=7<=m.geom_bodyid[j]<=11
 for goal in u:
  d.ctrl[:]=goal
  for _ in range(20):
   v=d.qvel.copy();step(m,d,1)
   foot=np.zeros(4)
   for i,(a,b)in enumerate(d.contact.geom):
    if a==0:
     mj.mj_contactForce(m,d,i,buf)
     foot[3 if head[b]else contact[b]]+=buf[0]
   arr.append(np.r_[d.qpos,v,d.actuator_force,d.qfrc_constraint[2],foot])
 a=np.array(arr)
 q=a[:,:22];vel=a[:,22:43];tau=a[:,43:58];touch=a[:,59:]
 np.savez_compressed(name+'.npz',qpos=q,vel=vel,ctrl=u,torque=tau,touch=touch,force=a[:,58])
 err=np.maximum(q[:,7:]-m.jnt_range[1:,1],m.jnt_range[1:,0]-q[:,7:])/RAD
 ang=np.degrees(np.arccos(np.clip(up(q[:,3:7])@up(m.key_qpos[0,3:7]),-1,1)))
 t=slice(-1000,None)
 stable=bool(np.all(ang[t]<5)&np.all(abs(q[t,2]-m.key_qpos[0,2])<.012)&np.all(touch[t,1:3]>3)&np.all(touch[t,[0,3]].sum(axis=1)<1)&np.all(np.linalg.norm(vel[t,:3],axis=1)<.06)&np.all(np.linalg.norm(vel[t,3:6],axis=1)<.45))
 out=dict(ok=stable,name=name,tilt=ang[-1],pitch=pitch(d),maximum_speed=abs(vel[:,6:]).max(),max_drive=np.where(vel[:,6:]*tau>.001,abs(vel[:,6:]),0).max(),peak=a[:,58].max(),head=touch[:,3].max(),sat=np.any(abs(tau)>.98066,axis=1).sum(),max_over=err.max(),per=np.maximum(err.max(axis=0),0).round(4))
 print(name,stable,round(float(out['pitch']),2),round(float(out['max_over']),3),np.round(out['per'],2),round(out['head']),round(out['maximum_speed'],2),flush=True)
 save(D/(name+'.json'),out)
def pack(u,folder='interim'):
 f=D/folder;f.mkdir(exist_ok=True)
 end=np.where(np.max(abs(u-E.ref),axis=1)>1.e-12)[0][-1]+1
 save(f/'back_params.json',dict(targets_rad=u[:end],period=.02))
if __name__=='__main__':
 init7()
 u=np.load('ec12.npz')['ctrl']
 pack(u)
 register(u,'baseline')
 u=mod2(json.load(open('evo2.json'))[0][1])
 register(u,'mid')
