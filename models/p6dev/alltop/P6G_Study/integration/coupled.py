from sync import *
from pathlib import Path
sys.path.insert(0,str(R/'P6/geom'))
from cadcheck import Guard,fcl
from scipy.spatial.transform import Rotation
def collect(root):
 g=Guard(root/'seat.xml');a='head_yaw_roll'
 base=g.objects[g.names.index(a)]
 f=[g.names.index('mouth/'+x)for x in ('F02_moving_fork','F03_drive_cheek')]
 assert g.node[g.names.index(a)]==8 and (g.node[f]==10).all()
 xs=np.arange(-8,11.01,.5);ys=np.arange(0.,30.01,.5)
 def transform(j,q):
  c=g.anchors[j];rot=Rotation.from_rotvec(g.axes[j]*np.deg2rad(q)).as_matrix()
  return rot,c-rot@c
 H=np.zeros((len(xs),len(ys),2),dtype=int);req=fcl.CollisionRequest()
 for i,x in enumerate(xs):
  A,t=transform(8,x)
  for j,y in enumerate(ys):
   B,u=transform(9,y);X=fcl.Transform(A@B,t+A@u)
   for k,b in enumerate(f):
    g.objects[b].setTransform(X)
    H[i,j,k]=int(fcl.collide(base,g.objects[b],req,fcl.CollisionResult())>0)
 return xs,ys,H
if __name__=='__main__':
 import csv
 _,_,b=collect(O);x,y,g=collect(S)
 diff=(g.max(2)>b.max(2));eq=g.max(2)
 print('F G new',b.max(2).sum(),eq.sum(),diff.sum(),len(x)*len(y))
 np.savez_compressed(D/'roll_mouth.npz',x=x,y=y,f=b,g=g)
 with (D/'roll_mouth.csv').open('w',encoding='utf-8-sig',newline='')as f:
  w=csv.writer(f);w.writerow(['头部横滚 °','下喙 °','P6F 接触叉','P6F 接触驱动片','P6G 接触叉','P6G 接触驱动片'])
  for i,X in enumerate(x):
   for j,Y in enumerate(y):w.writerow([X,Y,*b[i,j],*g[i,j]])
 rec=dict(count=int(len(x)*len(y)),old=int(b.max(2).sum()),now=int(eq.sum()),new=int(diff.sum()),first_contact={str(xx):float(y[e>0].min()) for xx,e in zip(x,eq)if np.any(e)})
 print(rec)
 save(D/'coupled.json',rec)
