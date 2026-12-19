from pulse import *
def variant(xml,kk=0.,kz=-36.9,ak=0.,az=3.7,gram=0.,short=0.,save=0.,heel=0.,ratio=1.,eff=1.,derate=1.):
 def mod(m,d):
  for idx,sig in [(0,1),(10,-1)]:
   if kk:
    m.jnt_stiffness[4+idx]+=kk
    m.qpos_spring[10+idx]=kz*DEG*sig
   if ak:
    m.jnt_stiffness[5+idx]+=ak
    m.qpos_spring[11+idx]=az*DEG*sig
   if gram:
    b=idx+5
    m.body_inertia[b]*=1+(gram*.001/m.body_mass[b]);m.body_mass[b]+=gram*.001
   if save:
    b=idx+6
    m.body_inertia[b]*=1-(save*.001/m.body_mass[b]);m.body_mass[b]-=save*.001
   if short:
    for b in [idx+4,idx+5]:
     m.body_pos[b+1,[0,2]]*=1.-short
     m.body_ipos[b,[0,2]]*=1.-short
     m.body_inertia[b]*=(1.-short)**2
  if any((gram,kk,ak,save,short)):
   mj.mj_setConst(m,d);mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
   if short:m.key_qpos[0,2]-=d.site_xpos[1,2]
   mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
   cm=d.subtree_com[1];y=d.site_xpos[1:,1]+np.array([-1,1])*.0097
   w=(cm[1]-y[1])/(y[0]-y[1]);ext=np.zeros(m.nv)
   for s,wi,yy in zip(('left','right'),(w,1-w),y):mj.mj_applyFT(m,d,-m.opt.gravity*m.body_mass.sum()*wi,np.zeros(3),np.array([cm[0],yy,0]),m.body(s+'_ankle_link').id,ext)
   hold=(d.qfrc_bias-d.qfrc_spring-ext)[6:];m.key_ctrl[0]=m.key_qpos[0,7:]+hold.round(5)/m.actuator_gainprm[:,0]
 return Test(xml,ratio=ratio,eff=eff,derate=derate,mod=mod)
def replay(t,x,rate=240,mode='hold',name=None):
 u=profile(t,x,rate)
 a=t.score(u,tail=72,mode=mode,exact=True,trace=D/(name+'.npz') if name else None)
 if name:(D/(name+'.json')).write_text(json.dumps(a,indent=2)+'\n')
 return dict(kg=a['kg'],**a['jump'],tilt=a['max_tilt_deg'],end=a['end_tilt_deg'],out=a['out_deg'],speed=a['speed_rad_s'],contact=a['other_contacts'],ankle_sat=max(a['axes'][s+'_ankle']['sat_ms']for s in ['left','right']),knee_sat=max(a['axes'][s+'_knee']['sat_ms']for s in ['left','right']))
if __name__=='__main__':
 import argparse
 p=argparse.ArgumentParser()
 p.add_argument('--xml',type=Path,default=S/'balance.xml');p.add_argument('--rate',type=float,default=240);p.add_argument('--base',default='p240.npz');p.add_argument('--name',default='screen')
 p.add_argument('--kk',type=float,default=0);p.add_argument('--kz',type=float,default=-36.9);p.add_argument('--ak',type=float,default=0);p.add_argument('--az',type=float,default=3.7);p.add_argument('--gram',type=float,default=10);p.add_argument('--ratio',type=float,default=1);p.add_argument('--eff',type=float,default=1);p.add_argument('--ng',type=int,default=0);a=p.parse_args()
 if a.ng:
  t=variant(a.xml,a.kk,a.kz,a.ak,a.az,a.gram,ratio=a.ratio,eff=a.eff)
  search(t,a.rate,a.name,a.ng,a.base)
  x=np.load(a.name+'.npz')['x']
  for mode in ['hold','linear']:print(mode,replay(t,x,a.rate,mode,a.name+'_'+mode))
 else:
  x=np.load(a.base)['x'];results=[]
  for kw in [{},{'gram':10},{'save':15},{'short':.10},{'ratio':1.35,'eff':.9,'gram':10}]+[dict(kk=k,kz=z,gram=10) for k in [.5,1,1.5,2,2.5,3,4,5,6,8] for z in [-36.9,-42,-48]]+[dict(ak=k,az=z,gram=10)for k in [1.,2.,3.,4.,6.]for z in [3.7,10,16]]:
   t=variant(a.xml,**kw)
   r=replay(t,x,a.rate);results.append(dict(kw=kw,**r))
   print(kw,*[round(r[k],3)for k in ['flight_ms','rise_mm','clearance_mm','out','end','speed','ankle_sat','knee_sat']],flush=True)
  (D/(a.name+'.json')).write_text(json.dumps(results,indent=2)+'\n')
