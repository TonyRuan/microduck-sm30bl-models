from two import *
import fcl
def get(xml):
 doc=et.parse(xml);r={}
 def visit(b,parent,pos):
  loc=pos+1000*np.fromstring(b.get('pos'),sep=' ')
  j=b.find('joint');node=parent if j is None else j.get('name')
  if node in ['head_yaw','head_roll','head_pitch','mouth']:
   for g in b.findall('geom[@class="art"]'):
    nm=g.get('name')[4:].replace('__','/')
    if nm==k:continue
    entry=doc.find(f".//mesh[@name='{g.get('mesh')}']")
    v=tm.load(xml.parent/entry.get('file'))
    q=Rotation.from_quat(np.roll(np.fromstring(g.attrib['quat'],sep=' '),-1)).as_matrix()
    r[nm]=(node,v.apply_transform(np.vstack([np.c_[q,loc+1000*np.fromstring(g.get('pos'),sep=' ')],[0.,0.,0.,1.]])))
  for item in b.findall('body'):visit(item,node,loc)
 visit(doc.find('.//body'),None,np.zeros(3))
 a=np.load(G/'geom/hardware.npz')
 for i,(nm,j)in enumerate(json.loads(str(a['meta']))):
  if j in (7,8,9,10):r[nm]=(['head_pitch','head_yaw','head_roll','mouth'][j-7],tm.Trimesh(a[f'v{i}'],a[f'f{i}']))
 return r
def frame(v):
 a=fcl.BVHModel();a.beginModel(len(v.faces),len(v.vertices));a.addSubModel(np.ascontiguousarray(v.vertices),np.ascontiguousarray(v.faces,dtype='int32'));a.endModel();return fcl.CollisionObject(a)
def run_checks():
 j=read(ROOT/'compact_small/outputs/frame/placement.json')['joints']
 def R(n,a):return tm.transformations.rotation_matrix(np.radians(a),j[n]['axis'],j[n]['center'])
 I=np.eye(4)
 poses={'head_pitch':[(float(a),R('head_yaw',-a))for a in np.arange(-10,8.001,.5)],'head_yaw':[(0.,I)],'head_roll':[(float(a),R('head_roll',a))for a in np.arange(-8,11.001,.5)],'mouth':[((int(a),int(b)),R('head_roll',a)@R('mouth',b))for a in [*range(-8,12,2),11]for b in range(0,31,5)]}
 B=get(G/'simulation/seat.xml');old=get(SIM/'simulation/seat.xml')
 sol=tm.load(D/f'print/{k}.stl').apply_transform(np.array(read(D/'summary.json')[k]['print_to_assembly']))
 records={}
 for nm,(node,n) in sorted(B.items(),key=lambda q:0 if q[0]=='mouth/REF_SM30BL_case'else 1):
  records[nm]={}
  for code,x,y in [('P6F',loadpart(k),old[nm][1]),('after',sol,n)]:
   a=frame(x);b=frame(y);res=[]
   for ang,T in poses[node]:
    b.setTransform(fcl.Transform(np.array(T[:3,:3]),np.array(T[:3,3])))
    d=fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult())
    res.append((float(d),ang))
   gap,deg=min(res)
   records[nm][code]=dict(min_gap_mm=gap,angle_deg=deg,samples=len(res),hit=sum(d<=0 for d,ang in res))
  if records[nm]['after']['min_gap_mm']<.25 or nm=='mouth/REF_SM30BL_case':print(nm,records[nm],flush=True)
 save(D/'sweep.json',records)
if __name__=='__main__':run_checks()
