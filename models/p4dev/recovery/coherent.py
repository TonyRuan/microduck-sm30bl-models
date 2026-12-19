from trial import *
def pose(m,q,theta=-12.7):
 d=setup(m,'stand');d.qpos[3:7]=[np.cos(theta*DEG/2),0,np.sin(theta*DEG/2),0]
 d.qpos[7:]+=make(q,m)-m.key_ctrl[0]
 mj.mj_forward(m,d)
 d.qpos[2]-=d.site('left_sole').xpos[2];mj.mj_forward(m,d)
 cm=d.subtree_com[1];ext=np.zeros(m.nv)
 y=np.array([d.site(s+'_sole').xpos[1] for s in ('left','right')])+np.array([-1,1])*.0097
 w=(cm[1]-y[1])/(y[0]-y[1])
 for s,v,yi in zip(('left','right'),[w,1-w],y):
  mj.mj_applyFT(m,d,-m.opt.gravity*m.body_mass.sum()*v,np.zeros(3),np.array([cm[0],yi,0.]),m.body(s+'_ankle_link').id,ext)
 hold=(d.qfrc_bias-d.qfrc_spring-ext)[6:]
 return d,hold,d.qpos[7:]+hold.round(5)/m.actuator_gainprm[:,0]
if __name__=='__main__':
 m=load(r=.24)
 for k in [-50,-40,-30,-20,-10,0,10,20]:
  for p in [-31,-37,-43,-49]:
   a=12.7-p+k
   if a>73: continue
   q=np.array([p,k,a,-6.6,-.3]);d,h,c=pose(m,q)
   print(p,k, round(a),round(d.qpos[2]*1000),round((d.subtree_com[1,0]-d.qpos[0])*1000,1),round((d.xpos[6,0]-d.qpos[0])*1000,1),h[2:5].round(2))
