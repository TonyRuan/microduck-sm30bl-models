from alltest import *
q=np.array(list(itertools.product(np.arange(-55,18,8),[-22,-12,-4,0,7,15,20])))
a=np.zeros((len(q),15));a[:,5]=np.deg2rad(q[:,0]);a[:,10]=np.deg2rad(q[:,1]);a[:,0]=-a[:,10]
R,t=g.fk(a)
for Fx in [-24,-18,-15,-9]:
 for Fy in [-6,-4,-3,-2,-1,0]:
  P=[18,-9,285];F=np.array([Fx,Fy,223])
  hit=[scan(rot,pos,point(v[0],P),F,1.5)for v,rot,pos in zip(q,R,t)]
  print(Fx,Fy,sum(bool(h)for h in hit),set(h for group in hit for h in group),flush=True)
