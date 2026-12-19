from basics import *
def tilt(m,deg,axis='f',speed=0,side=0):
 a,b= {'f':(deg,side),'b':(-deg,side),'l':(side,-deg),'r':(side,deg)}[axis]
 d=setup(m,'ff',extra=a-40.7,roll=b,drop=.0001)
 d.qvel[3:5]=np.array([b,a])*speed*DEG/max(deg,.01)
 d.qvel[:2]=d.qvel[[4,3]]*[.2,-.2]
 return d
if __name__=='__main__':
 m=load()
 for case in 'fblr':
  for speed in (0,42):
   for de in [4,6,8,10,12,15,18,21,24,27,30,35]:
    d=tilt(m,de,case,speed);run(m,d,d.ctrl,.95)
    if d.qpos[2]<.18:print('fail from',case,speed,de);break
