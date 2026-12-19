from initbrake import *
from brake import Brake
from evaluate import standing
def check(tag):
 m,p,d,b=load(tag);ctrl=Brake()
 ok=[];heads=[];osc=[];cmd=[];bad=0;contact=0
 for i in range(90,250):
  u=ctrl.step(d,i,b.step(d,i,U['rise'][i] if i<140 else m.key_ctrl[0]))
  if np.any((u>m.actuator_ctrlrange[:,1])|(u<m.actuator_ctrlrange[:,0])):bad+=1
  cmd.append(u)
  z,t,q=step(m,p,d,u);heads.extend(z[:,6]);osc.append(fwd(d.qpos[3:7])[0])
  contact=max(contact,z[:,:4].max());ok.append(standing(m,d)and min(z[-1,4:6])>3 and sum(z[-1,6:8])<1)
 print(tag,'choice',ctrl.choice,'ok',sum(ok[-50:]),'head',max(heads),'stop',round(contact,3),'gmax',round(max(osc),2),'controlviol',bad,'step',round(abs(np.diff(cmd,axis=0)).max()/RAD,2),flush=True)
if __name__=='__main__':
 with Pool(3)as p:p.map(check,tags+['right3','prone1'])
