"""Cover the full two-axis rectangle by recursively bounding distance from each tile centre."""
from sweep import *
def proof(obj,pivot,j,ry,rr,threshold=.805):
 stack=[(0.,0.,6.,11. if rr else 0.)];n=0;low=np.inf;sample=np.inf;angles=None;fails=[]
 while stack:
  y,r,dy,dr=stack.pop();obj.setTransform(eff(j,y,r))
  val,_=distance(obj,pivot);n+=1
  if val<sample:sample=val;angles=[y,r]
  bound=val-np.deg2rad(ry*dy+rr*dr)
  if bound>=threshold:
   low=min(low,bound);continue
  if val<threshold or (dy<.002 and dr<.002):
   fails.append([val,y,r,dy,dr]);low=None;break
  if ry*dy>=rr*dr:
   stack.extend([(y+v*dy/2,r,dy/2,dr) for v in [1,-1]])
  else:stack.extend([(y,r+v*dr/2,dy,dr/2) for v in [1,-1]])
 return dict(samples=n,low_mm=low,witness_mm=sample,witness_yaw_roll_deg=angles,failed=fails)
if __name__=='__main__':
 new=setup();result={}
 for j in [0,1]:
  for k,n in enumerate(g.node):
   if n not in (j*10+1,j*10+2):continue
   key=g.names[k];ry,rr=radius(key,j)
   result[key]=proof(g.objects[k],new,j,ry,rr)
   r=result[key]
   print(key,r['samples'],r['low_mm'],r['failed'],flush=True)
 save(D/'interval.json',result)
