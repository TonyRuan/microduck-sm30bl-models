from validate import *
def trial(name,angles):
 d0=loadstate(name+'init');cm=contactmap(m)
 for a in angles:
  ag=Tune(m,d0);ag.angle=10.;ag.abort=False;ag.enter('roll',fwd(d0.qpos[3:7]));ag.t=4;d=copy.copy(d0)
  start=78
  ag.seq[:,5]+=a*RAD*np.interp(np.arange(140),[start,start+11,122,137],[0,1,1,0])
  info=[]
  for i in range(4,140):
   u,k=ag.act(d);d.ctrl[:]=u
   for j in range(20):
    limit(m,d);s=support({},d);mj.mj_step(m,d);hf=0.
    for b,(r,w) in enumerate(d.contact.geom):
     if r*w or cm[r+w]!=3:continue
     buf=np.zeros(6);mj.mj_contactForce(m,d,b,buf);hf+=buf[0]
    info.append([hf,d.actuator_force[5],d.qpos[12]/RAD,*fwd(d.qpos[3:7])])
  x=np.array(info);print(name,a,'g',x[-1,3:].round(3),'peak',round(np.convolve(x[:,0],np.ones(5)*.2,'valid').max(),1),'rms',round(np.mean(x[:,1]**2)**.5,3),'theta',round(x[-1,2],2),flush=True)
if __name__=='__main__':
 for k in CASES[int(sys.argv[1])::2]:trial(k,[0.,8.,11.,16.,20.])
