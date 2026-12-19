"""Cross-assembly insertion routes in neutral CAD reference frame."""
from check import *
matrix={t['name']:np.array(t['matrix'])for t in load(F/'assembly/parts.json')}
changed=set(load(AG/'joint/mass.json'))
def group(side,part,shift):
 result=[]
 for name in names:
  if not name.startswith(side+'_'+part+'/'):continue
  if '_port_' in name and not (part=='knee' and '/moving_port_' in name):continue
  leaf=name.split('/')[-1]
  if leaf in changed:m=tm.load(AG/'joint/cad'/(leaf+'.stl')).apply_transform(matrix[name.replace('/','__')])
  else:m=loadpart(name)
  m.apply_translation(shift)
  result.append((name,m))
 return result
def trial(A,B,v,ds=.1,dist=False):
 v=np.array(v,dtype=float);v/=np.linalg.norm(v)
 a=np.stack([m.bounds for k,m in A]);b=np.stack([m.bounds for k,m in B]);lo=a[:,0,None,:]-b[None,:,1,:];hi=b[None,:,0,:]-a[:,1,None,:]
 oa=[collision_obj(m)for k,m in A];ob=[collision_obj(m)for k,m in B];req=fcl.CollisionRequest();dr=fcl.DistanceRequest()
 span=max(0.,min((b[:,1,j].max()-a[:,0,j].min())/v[j] if v[j]>0 else (b[:,0,j].min()-a[:,1,j].max())/v[j] for j in range(3)if abs(v[j])>1e-7))
 steps=np.arange(0,span+ds,ds)
 rec=dict(direction=v,finish_mm=span,sample_spacing=ds,samples=len(steps),hit=None)
 minimum=(1.,None,None)
 for d0 in steps:
  t=d0*v
  gap=np.maximum(lo+t,hi-t).max(axis=2)
  pairs=np.argwhere(gap<(minimum[0] if dist else 0.000001))
  for i in np.unique(pairs[:,0]):oa[i].setTranslation(t)
  for i,j in pairs:
   if fcl.collide(oa[i],ob[j],req,fcl.CollisionResult()):
    if d0==0 and 'foot' in A[i][0]:
     vol=(solid(A[i][1])^solid(B[j][1])).volume()
     if vol<.0001:
      rec.setdefault('zero_volume_mating_surface',[]).append(dict(pair=[A[i][0],B[j][0]],intersection_mm3=vol))
      continue
    rec['hit']=dict(at_mm=d0,part=[A[i][0],B[j][0]])
    return rec
   if dist:
    z=fcl.distance(oa[i],ob[j],dr,fcl.DistanceResult())
    if z<minimum[0]:minimum=(z,d0,[A[i][0],B[j][0]])
 if dist:rec.update(min_gap_mm=minimum[0],closest_d_mm=minimum[1],closest=minimum[2])
 return rec
def run():
 path=D/'d4_x0';out={}
 for side,j in [('left',12),('right',21)]:
  l=side+'_shin';s=[(l,tm.load(path/(l+'.stl')))]
  k=group(side,'knee',[0,0,0]);a=group(side,'ankle',load(path/(l+'.json'))['shift'])
  for seq,A,B,v in [(j,s,[(n,m)for n,m in k if '_port_' not in n],[0,0,-1]),(j+1,s+k,a,[.01,0,1])]:
   t=trial(A,B,v)
   print(seq,t,flush=True)
   out[seq]=dict(moving=[n for n,m in A],fixed=[n for n,m in B],route=t)
   if t['hit']:
    opts=[]
    for dx in [0,.025,.05,.1,.2,.5,1,2,5,10]:
     r=trial(A,B,[dx,0,1]);opts.append(r)
     if not r['hit']:break
    out[seq]['trials']=opts
   dump(D/'path.json',out)
if __name__=='__main__':run()
