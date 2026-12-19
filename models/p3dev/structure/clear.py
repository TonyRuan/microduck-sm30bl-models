from support import *
sys.path.insert(0,str(B))
import geometry as geo
mm={}
def local(m,side='left',full=False):
 if side not in mm:mm[side]=geo.loadparts(side)
 leg=geo.obj(m);s=1 if side=='left'else -1
 txt={}
 for n,(z,link)in mm[side].items():
  if link not in ['hip_pitch','knee','ankle','hip_roll','hip_yaw']or n in ['foot','shin']:continue
  v=z.copy()
  if n.startswith('ankle/'):v.apply_translation([0,-s*10,0])
  o=geo.obj(v)
  if link=='knee':
   gap=min((geo.measure(leg,o,delta=a)[0],0)for a in [[0.,0.,0.]])
  elif link=='ankle':
   gap=min((geo.measure(leg,o,phi=a,x0=geo.center('ankle',side)+[0,-s*10,0])[0],a)for a in np.arange(-10,17,2))
  elif link in ['hip_pitch','hip_roll','hip_yaw']:
   gap=min((geo.measure(leg,o,phi=a,x0=geo.center('knee',side))[0],a)for a in np.r_[np.arange(-53,1,2),0])
  if gap[0]<.5 and not (n in ['knee/F02_moving_fork','ankle/F01_fixed_saddle']or '_port_' in n):txt[n]=gap
 return txt
if __name__=='__main__':
 for i in sys.argv[1:]:
  print(i,local(tm.load(D/'scan'/i/'left_shin.stl')))
