from coherent import *
def loadP(r=.224,off=.0015,gap=.016,H=.112,w=.005,A=105,mass=.175,skip=20,**kwargs):
 return load(r=r,off=off,gap=gap,A=A,w=w,H=H,mass=mass*(A/(A-skip)),skip=skip,**kwargs)
def hang(m,q,theta=-12.7):
 d,hold,c=pose(m,q,theta)
 return d.qpos[7:]+d.qfrc_bias[6:]/m.actuator_gainprm[:,0]
def assess(m,case,q=np.array([-7.,16,35.7,-6.6,-.3]),rate=90.,t1=1.9,t2=1.9,t3=1.2,show=False,rec=False):
 d=init(m,case)
 pose1=hang(m,q)
 old=d.ctrl.copy()
 seq=[]
 for st,sec,slew in [(m.key_ctrl[0],t1,rate),(pose1,t2,rate),(m.key_ctrl[0],t3,rate*.52)]:
  seq+=[(st,slew)]*round(sec*50)
 out=[]
 for j,(g,slew)in enumerate(seq):
  old+=np.clip(g-old,-slew*.02*DEG,slew*.02*DEG)
  z=rollout(m,d,old,keep=rec)
  if rec:out.append(z)
  if show and j%10==9:
   print(j+1,round(angle(d),1),round(d.qpos[2]*1000),round(d.qvel[4],2),np.round(d.qpos[9:14]/DEG,1),contacts(m,d)[:3])
 if rec:return d,np.vstack(out)
 return d
if __name__=='__main__':
 for radius in [.202,.216,.227,.240,.255]:
  m=loadP(r=radius)
  print('=====radius',radius,m.body_mass.sum())
  for case in ('prone','back','ff','fb','stand'):
   d=assess(m,case)
   print(case,describe(m,d),flush=True)
