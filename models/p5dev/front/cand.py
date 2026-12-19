from basic import *
import copy
from beam import details
def replay(network,c='prone',d=None,track=False):
 d=start(c)[0] if d is None else copy.copy(d);U=[]
 for frames,sr,target,*_ in network:
  u=slew(d,np.tile(make(np.array(target)),(frames,1)),sr)
  out=step(d,u);U.extend(u)
  if track:print(details(d).round(1),'|',out.round(2),contacts(d),np.round(1000*(d.subtree_com[1]-d.qpos[:3]),1))
 return d,U
if __name__=='__main__':
 p=read(sys.argv[1]);d,U=replay(p,sys.argv[2],track=True)
 print(d.qpos[7:]/RAD)
 for c in d.contact[:8]:print(m.geom(c.geom[1]).name, (1000*(c.pos-d.subtree_com[1])).round(1))
