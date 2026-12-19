from geom import *
from scipy.spatial import cKDTree
import shutil
R=Rotation.from_euler('y',-50,degrees=True).as_matrix()
anchor=np.array([-57.959832,62.3,110.647952]);t=anchor-R@anchor
def cut(sign=1,depth=111.22,start=87.4,rad=1.5):
 # In the +50° pose, remove only the shin's distal flange above the plane.
 # local axes x = z50, y = y50, z = -x50
 a=np.linspace(np.pi,1.5*np.pi,31)
 p=[[depth+rad+rad*np.cos(j),start+rad+rad*np.sin(j)]for j in a]
 p+= [[135.,start],[135.,105.],[depth,105.]]
 o=md.CrossSection([p]).extrude(46).translate([0,0,4])
 M=np.array([[0.,0,-1],[0,1,0],[1.,0,0]])
 main=o.transform(np.column_stack((R.T@M,-R.T@t)));tip=md.Manifold.cube((6.0,7.6,10.5)).translate((-24.48,80.72,78.9))
 pad=md.Manifold.cube((20.,13.,10.)).translate((-28.,76.0,120.66)).transform(np.column_stack((R.T,-R.T@t)))
 return (main+tip+pad).scale((1,sign,1))
def geo(k,a):
 stale=tr.load(basefiles[k]);st=solid(stale)
 tool=cut(1 if k.startswith('left')else -1,*a)
 print(k,(st^tool).volume(),(st^tool).bounding_box(),flush=True)
 obj=st-tool;print('old/new genus',st.genus(),obj.genus())
 return mesh(obj.simplify(.00025))
def test(k,m):
 side=k.split('_')[0]
 thigh=tr.load(basefiles[side+'_thigh']);b=make(thigh.vertices,thigh.faces);s=make(m.vertices,m.faces)
 def check(angle):
  rot=Rotation.from_euler('y',-angle,degrees=True).as_matrix();t=anchor-rot@anchor
  s.setTransform(fcl.Transform(rot,t))
  q=fcl.DistanceResult()
  d=fcl.distance(s,b,fcl.DistanceRequest(enable_nearest_points=True),q)
  return d,q.nearest_points
 vals=np.arange(-86.,50.001,.25)
 gaps=[check(q)[0]for q in vals]
 print(k,'gap', min(gaps),vals[np.argmin(gaps)],check(50.),flush=True)
 return min(gaps)
def build(folder,args):
 for f in ['cad','print']:(folder/f).mkdir(exist_ok=True,parents=True)
 for k in keys:
  if k.endswith('thigh'):
   for f in ['cad','print']:shutil.copyfile(L/f/(k+'.stl'),folder/f/(k+'.stl'))
   continue
  m=geo(k,args)
  T=np.asarray(read(L/'summary.json')[k]['print_transform'])
  for where,W in [('cad',np.eye(4)),('print',T)]:
   p=m.copy().apply_transform(W);f=folder/where/(k+'.stl');p.export(f);q=tr.load(f);assert q.is_volume and q.body_count==1 and q.is_watertight
  test(k,tr.load(folder/'cad'/(k+'.stl')))
if __name__=='__main__':build(D/sys.argv[1],list(map(float,sys.argv[2:])))
