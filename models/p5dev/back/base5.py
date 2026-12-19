from pathlib import Path
import sys
sys.dont_write_bytecode=True
D=Path(__file__).resolve().parent
P4=D.parents[1]/'p4dev/MicroDuck_SM30BL_P4'
P3=D.parents[1]/'MicroDuck_P3_Sim_R1'
sys.path.insert(0,str(P4/'recovery'))
from validate_recovery import *
from coach import pitch,side
base=P4/'simulation/balance.xml'
def initial(case='back',**kw):
 m=build(base,**kw);d=setup(m,case)
 return m,d
def step(m,d,n=20):
 for _ in range(n):
  v=d.qvel[6:]/WMAX
  m.actuator_forcerange[:,0]=-TMAX*np.clip((1+v)*3,.0001,1.)
  m.actuator_forcerange[:,1]=TMAX*np.clip((1-v)*3,.0001,1.)
  mj.mj_step(m,d)
def show(m,d):
 c=set(m.geom(y).name for x,y in d.contact.geom if x==0)
 print(round(d.time,2),round(pitch(d),1),round(side(d),1),round(d.qpos[2]*1000,1),round(d.subtree_com[1,2]*1e3,1),np.round(d.qpos[9:14]/RAD,1),sorted(set(x[0:16]for x in c))[:4])
def old(case='back'):
 x=json.load(open(P3/('recovery' if case=='back'else 'route')/('recover_'+case+'.json')))['x']
 return [(np.array(a[:-1]),round(a[-1]*50))for a in x]
if __name__=='__main__':
 for case in ('back','fb'):
  m,d=initial(case)
  for _ in range(15):
   step(m,d,100 if d.time<1 else 320)
   show(m,d)
  for a,n in old(case):
   for _ in range(n):
    d.ctrl[:]+=np.clip(a-d.ctrl,-6.8*RAD,6.8*RAD)
    step(m,d)
   show(m,d)
  step(m,d,500);show(m,d)
