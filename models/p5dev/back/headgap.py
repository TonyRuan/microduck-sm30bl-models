from eval8 import *
m,d=initial();a=np.load('candidate8.npz')
for i in range(40,70,3):
 d.qpos[:]=a['qpos'][20*i]
 def gap():
  z=d.qpos[2]
  d.qpos[2]=-.4
  mj.mj_forward(m,d)
  h=min(x.dist for x in d.contact if x.geom1==0 and m.geom_bodyid[x.geom2]in (7,8,9,10,11))+.4+z
  d.qpos[2]=z
  return round(h*1000,1)
 n,h=d.qpos[12:14]/RAD
 g=gap();vals=[]
 for hn in [-37,-20,0,20,45]:
  d.qpos[12:14]=[17*RAD,hn*RAD];vals.append(gap())
 print(i,round(pitch(d),2),round(n,1),round(h,1),g,vals)
