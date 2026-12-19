from base import *
from scipy.spatial.transform import Rotation
import fcl
g,obj=load()
def scan(key,size,c,x):
 test=fcl.CollisionObject(fcl.Box(*size),fcl.Transform(np.array(c,float)))
 R,t=g.fk(x);mask=np.all(g.node[:,None]==np.arange(6,11),axis=1)
 mn=[1e3,'',0]
 count=0
 for i,(n,(j,z))in enumerate(obj.items()):
  if j not in range(6,11):continue
  mid=(R[:,j]@g.mid[i])+t[:,j]
  h=np.abs(R[:,j])@g.half[i]+np.asarray(size)*.5
  ix=np.where((np.abs(mid-c)<=h+10).all(axis=1))[0]
  for ii in ix:
   u=g.objects[i];u.setTransform(fcl.Transform(R[ii,j],t[ii,j]))
   if fcl.collide(test,u,fcl.CollisionRequest(),fcl.CollisionResult()):count+=1
   elif ii%13:continue
   val=fcl.distance(test,u,fcl.DistanceRequest(),fcl.DistanceResult())
   if val<mn[0]:mn=[val,n,x[ii,5:10]/np.pi*180]
 print(key,count,mn,flush=True)
a,b=np.meshgrid(np.arange(-53,17,4),np.arange(-52,53,4));q=np.zeros((a.size,15));q[:,5]=a.ravel();q[:,6]=b.ravel()
qq=[]
for k in range(5):
 x=q.copy();x[:,7]=[0,7,7,-8,-8][k];x[:,8]=[0,9,-6,9,-6][k]
 qq.extend(x[(x[:,6]>1.25*x[:,5]-52)])
x=np.deg2rad(qq)
for cx in (-14,-31,-47,-63):
 scan(cx,[52,90,24],[cx,0,258],x)
scan('battery',[52,68,164],[-68,0,165],x)
