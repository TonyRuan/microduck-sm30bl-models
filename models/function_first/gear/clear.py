from train import *
import fcl,sys
def fcl_obj(m):
 b=fcl.BVHModel();b.beginModel(len(m.vertices),len(m.faces));b.addSubModel(np.array(m.vertices),np.asarray(m.faces,dtype=np.int32));b.endModel()
 return fcl.CollisionObject(b)
def mat(b,T):b.setTransform(fcl.Transform(T[:3,:3],T[:3,3]))
def test(n=289):
 m={k:tm.load(D/'cad'/(k+'.stl')).apply_translation(-off)for k in ['A','BC','D','neck_front']}
 gears=list(m); keys=[]
 for i,c in enumerate(cc):
  k=c['name']
  if k in ['neck_front','neck_pitch/F03_drive_cheek']:continue
  p=np.array(c['corners_mm'])-off
  if not np.all((p.max(0)>[-60,-28,-74])&(p.min(0)<[75,70,123])):continue
  keys.append(k);m[k]=read(k)
 g={k:fcl_obj(v) for k,v in m.items()}
 static=lambda k:cc[names.index(k)]['motion'] not in ['neck_pitch','head_pitch','head_yaw','head_roll','mouth']
 pairs=[(a,b) for i,a in enumerate(gears) for b in keys+gears[i+1:]
        if (a,b) not in [('A','neck_pitch/REF_SM30BL_horn'),('A','neck_pitch/moving_hardware'),('D','neck_pitch/F02_moving_fork')]]
 for i in range(len(pairs)-1,-1,-1):
  a,b=pairs[i]
  if a=='neck_front' and b in keys and not static(b):
   if b.startswith(('neck_pitch/','head_pitch/')) and not b.endswith(('rear_plugs','REF_SM30BL_case','F02_moving_fork','F03_drive_cheek')):pairs.pop(i)
 pts=np.array([[(b.max(0)+b.min(0))*.5,np.ptp(b,axis=0)*.5]for b in (a.bounds for a in m.values())])
 inds=list(m);idx=np.array([(inds.index(a),inds.index(b))for a,b in pairs])
 out={};fail={};rr=fcl.CollisionRequest();dr=fcl.DistanceRequest()
 for angd in np.linspace(-55,17,n):
  q=np.deg2rad(angd);ts=np.array([trans(k if k in gears else 'D' if static(k) else 'neck_front',q) for k in inds])
  center=(ts[:,:3,:3]@pts[:,0,:,None]).squeeze(-1)+ts[:,:3,3]
  half=(abs(ts[:,:3,:3])@pts[:,1,:,None]).squeeze(-1)
  for k,t in zip(inds,ts):mat(g[k],t)
  a,b=idx.T
  for ii in np.where((abs(center[a]-center[b])-half[a]-half[b]<1.5).all(axis=1))[0]:
   a,b=pairs[ii];key=a+' <> '+b
   hit=fcl.collide(g[a],g[b],rr,fcl.CollisionResult())
   if hit:fail.setdefault(key,[]).append(float(angd))
   if hit:gap=0.
   elif (a,b) in [('A','BC'),('BC','D')] or key not in out or out[key][0]>.01:gap=fcl.distance(g[a],g[b],dr,fcl.DistanceResult())
   else:continue
   if key not in out or gap<out[key][0]:out[key]=[float(gap),float(angd)]
 print('collisions',[(k,min(v),max(v),len(v)) for k,v in fail.items()])
 print('minimum',sorted(out.items(),key=lambda p:p[1])[:14])
 (D/'sweep.json').write_text(json.dumps(dict(n=n,pairs=len(pairs),fail=fail,minima=out),indent=2))
if __name__=='__main__':test(int(sys.argv[1]) if len(sys.argv)>1 else 289)
