from path import *
l='left_shin'
s=tm.load(D/'d4_x0/left_shin.stl')
a=group('left','ankle',[0,-4,0]);obj=collision_obj(s)
o=[(k,collision_obj(m))for k,m in a]
def hit(xyz):
 obj.setTranslation(np.array(xyz,dtype=float))
 for k,w in o:
  if fcl.collide(obj,w,fcl.CollisionRequest(),fcl.CollisionResult()):return k
def show(pt):
 obj.setTranslation(np.array(pt,dtype=float));r=fcl.CollisionResult()
 fcl.collide(obj,o[0][1],fcl.CollisionRequest(num_max_contacts=300,enable_contact=True),r)
 p=np.array([x.pos for x in r.contacts])
 if len(p):print(pt,p.min(0),p.max(0))
if __name__=='__main__':
 for v in [[.007,0,.7],[.7,0,0],[0,1,0],[0,-1,0],[0,0,-.7]]:show(v)
 vec=np.array([j for j in itertools.product([0,.015,.1,.25,.5,1,2,4,10],np.linspace(-3,3,13),[-1,0,1]) if np.linalg.norm(j)>0]);vec=vec/np.linalg.norm(vec,axis=1)[:,None]
 for step in [.9,1.5,3,6,10,25,40]:
  vec=np.array([v for v in vec if not hit(v*step)]);print(step,len(vec),vec[:3],flush=True)
