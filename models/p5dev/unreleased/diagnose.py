from tune import *
def examine(case,spec,tag='first'):
 filename=D/'logs'/(tag+case+'0.00045.npz')
 ref=data(str(filename),.15,1.)
 g=235;m=model(g,.75);d=copy.copy(initial(case,g,.75,0,spec.get('wait',2.),spec.get('pitch',0.),0,1))
 pi=Track(m,ref,1.,.15);pi.reset(d);buf=np.empty((20,8))
 for t in range(len(ref['command'])):
  er=observe(d)-ref['state'][t]
  if t%8==0:print(t,np.round([d.qpos[2]*1000, fwd(d.qpos[3:7])[0], 1000*er[0],np.linalg.norm(er[1:4])*57.3,np.max(abs(er[4:19]))*57.3,np.max(abs(er[19:25])),np.max(abs(pi.prev))/RAD],3))
  fast(m,d,pi.act(d),buf)
if __name__=='__main__':examine('prone',dict(wait=2.2))
