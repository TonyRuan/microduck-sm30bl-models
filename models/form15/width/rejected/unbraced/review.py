from check import *
def narrow():
 a,b=[collision_obj(loadpart(side+'_yaw_roll')) for side in ('left','right')]
 rec=[]
 for d in (0,0.5,1,1.1,1.15,1.2,1.5,2,4,6):
  for obj,s in [(a,-1),(b,1)]:obj.setTransform(fcl.Transform(np.eye(3),[0.,s*d,0]))
  rec.append(dict(in_mm=d,cross=bool(fcl.collide(a,b,fcl.CollisionRequest(),fcl.CollisionResult())),gap_mm=fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult())))
 dump(D/'narrow.json',rec)
 print('whole',[(r['in_mm'],r['cross'],round(r['gap_mm'],2))for r in rec])
def inspect(tag):
 p=D/tag
 w=[]
 for s in ['left','right']:
  k=s+'_shin'
  o=load(p/(k+'.json'))
  assert o['sha256']==hashlib.sha256((p/(k+'.stl')).read_bytes()).hexdigest()
  assert o['slice']['sha256']==hashlib.sha256((p/'print'/(k+'.stl')).read_bytes()).hexdigest()
  assert o['mass_g']==load(p/'sliced.json')[k]
  m=tm.load(p/(k+'.stl'));body=solid(m)
  holes=[]
  for c,n,H in o['ports']:
   n=np.array(n)
   for h in H:
    h=np.array(h)
    seat=pin(h,n,.025,3.48,3.25)-pin(h,n,0,4,1.70)
    losses=(seat-body).volume();bore=(pin(h,n,0,3.5,1.69)^body).volume()
    assert losses<.001 and bore<.001,(losses,bore)
    holes.append(dict(bore_overlap_mm3=max(0,bore),bearing_material_missing_mm3=max(0,losses)))
  w.append(dict(name=k,volume=m.is_volume,components=m.body_count,holes=holes))
 fe=[]
 xlo=-37.35-(-29.459832);ylo=78.204-78.9;zlo=-50.047952
 for dx in (1.4,1.8):
  state=load(p/f'stiff_{dx}.json')
  assert state['candidate']['sha256']==load(p/'left_shin.json')['sha256']
  old,new=[np.linalg.inv(state[k]['stiffness'])for k in ['stock','candidate']]
  loads=[]
  for xf,yf in itertools.product([-20,0,20],[-14,0,14]):
   r=np.array([xlo+xf,ylo+yf,zlo])
   f=np.array([0.,0.,10.]);v=np.r_[f,np.cross(r,f)]
   oldDef=float(v@old@v)/10;newDef=float(v@new@v)/10
   loads.append(dict(x_mm=xf,y_mm=yf,base_mm=oldDef,proposed_mm=newDef,relative_stiffness=oldDef/newDef))
  print(tag,dx,'center',round(loads[4]['relative_stiffness'],3),'min',round(min(t['relative_stiffness']for t in loads),3),'max mm',round(max(t['proposed_mm']for t in loads),3))
  fe.append(dict(pitch=dx,test=loads))
 dump(p/'review.json',dict(parts=w,vertical_case=fe))
if __name__=='__main__':
 narrow()
 for tag in sys.argv[1:] or ['d6_x0','d6_x2','d8_x0','d8_x2']:inspect(tag)
