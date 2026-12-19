"""Instantaneous COM speed in a symmetric fixed-foot vertical stroke, torso and neck locked."""
from ballistic import *
def stroke(t):
 m=t.m;d=t.d
 mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 pts=d.xpos[[4,5,6]][:,[0,2]].copy()
 v=np.diff(pts,axis=0);l1,l2=np.linalg.norm(v,axis=1);x,z=pts[-1]-pts[0];phi0=np.arctan2(v[:,0],-v[:,1]);key=d.qpos.copy()
 stand=d.site_xpos[1:].copy();vh=[];qs=[]
 def qdrop(drop):
  zz=z+drop;L=np.hypot(x,zz);phi=np.arctan2(x,-zz)
  f=phi-np.arccos((L*L+l1*l1-l2*l2)/(2*L*l1));g=phi+np.arccos((L*L+l2*l2-l1*l1)/(2*L*l2));a,b=phi0-[f,g]
  q=key.copy();q[2]-=drop;q[9:12]+=[a,a-b,-b];q[19:22]-=[a,a-b,-b];return q
 for i in np.arange(-5.,21.01,.025):
  s=i*.001
  q=qdrop(s)
  if not ((q[7:]>=t.bounds[:,0])&(q[7:]<=t.bounds[:,1])).all():continue
  d.qpos[:]=q;mj.mj_forward(m,d)
  assert np.max(abs(d.site_xpos[1:]-stand))<1.e-7
  dq=np.delete((qdrop(s-1.e-7)-qdrop(s+1.e-7))/(2.e-7),3)
  J=np.zeros((3,m.nv));mj.mj_jacSubtreeCom(m,d,J,1)
  vmax=1/np.max(abs(dq[6:])/t.noload)
  j=np.argmax(abs(dq[6:])/t.noload)
  vh.append(dict(drop_mm=i,axis=t.names[j],com_gain=(J@dq)[2],torso_speed=vmax,com_speed=vmax*(J@dq)[2],ballistic_mm=1000*(vmax*(J@dq)[2])**2/(2*G),knee=q[10]/DEG,ankle=q[11]/DEG))
 return dict(low=vh[-1],high=vh[0],stand=min(vh,key=lambda z:abs(z['drop_mm'])),fastest=max(vh,key=lambda z:z['com_speed']))
if __name__=='__main__':
 import argparse
 p=argparse.ArgumentParser();p.add_argument('--xml',type=Path,default=S/'balance.xml');p.add_argument('--out',default='stroke');a=p.parse_args()
 test=Test(a.xml)
 x=stroke(test);print(x)
 (D/(a.out+'.json')).write_text(json.dumps(x,indent=2)+'\n')
