"""Parameterized in-plane topology screening. CST membrane with four hole supports.
Only relative stiffness under several simple unit loads, no out-of-plane prediction.
"""
from pathlib import Path
import numpy as np, shapely as s, trimesh as tm, json, itertools
from shapely.geometry import Point,Polygon,LineString
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu
D=Path(__file__).resolve().parent
part=tm.load(D.parents[1]/'P6B_FDM/print/face.stl')
paths=sorted([Polygon(p[:,:2]).buffer(0) for p in part.section([0,0,1],[0,0,.10]).discrete],key=lambda x:-x.area)
outline=paths[0].simplify(.08)
profile=outline.difference(s.union_all(paths[1:]))
boss=np.array([[20.55,20.67],[20.55,43.87],[119.75,20.67],[119.75,43.87]])
eye=np.array([69.99,31.73])
def make(w,b,t,d,diag):
 keep=[Point(*c).buffer(7.55) for c in boss]+[Point(*eye).buffer(18.45+b),Point(31.59,42.93).buffer(10.05),LineString([(27.59,21.03),(35.59,21.03)]).buffer(3.55)]
 keep+=[s.union_all([q for q in paths[1:] if 98<q.centroid.x<116]).convex_hull.buffer(2.35)]
 for x in [20.55,119.75]:
  keep+=[LineString([(x,20.67),(x,43.87)]).buffer(w/2)]
  for y in [20.67,43.87]:
   keep+=[LineString([(x,y),(70,31.73+(y-32)*t)]).buffer(w/2)]
  if diag:keep+=[LineString([(x,43.87),(70,diag)]).buffer(w/2)]
 if d:keep+=[LineString([(70,3),(70,67)]).buffer(d/2)]
 raw=outline.buffer(-b-1.65).difference(s.union_all(keep))
 # Open projected regions with R >= 3.1 mm and avoid narrow dividers.
 rounded=raw.buffer(-3.1).buffer(3.09).simplify(.045)
 cuts=[p for p in s.get_parts(rounded) if p.area>65 and not p.interiors]
 assert all(p.distance(q)>2.0 for p,q in itertools.combinations(cuts,2))
 return cuts
def testgrid(h):
 y,x=np.mgrid[.17:69:h,.27:140:h];v=np.stack([x.ravel(),y.ravel()],axis=-1)
 ii=np.arange(x.size).reshape(x.shape)[:-1,:-1].ravel();n=x.shape[1]
 ij=np.array([[0,1,n+1],[0,n+1,n]])
 T=(ii[:,None,None]+ij).reshape(-1,3)
 own=s.contains_xy(profile,*v[T].mean(1).T)
 M=np.array([[1,.32,0],[.32,1,0],[0,0,.34]])/(1-.32**2)
 K=[]
 for tr in ij:
  gx,gy=np.linalg.inv(np.c_[np.ones(3),v[tr]])[1:]
  A=np.zeros((3,6));A[0,0::2]=A[2,1::2]=gx;A[1,1::2]=A[2,0::2]=gy
  K.append((A.T@M@A)*h*h/2)
 K=np.array(K);Z=np.arange(len(own))[own]%2;T=T[own];mid=v[T].mean(1)
 L=np.linalg.norm(v[:,None,:]-boss,axis=2)
 def solve(holes):
  free=~s.contains_xy(holes,*mid.T)
  dof=(T[free,:,None]*2+np.arange(2)).reshape(-1,6)
  active=np.zeros(len(v),bool);active[T[free].ravel()]=True
  fixed=L.min(1)<4.6
  ind=np.flatnonzero((active&~fixed).repeat(2))
  Mat=coo_matrix((K[Z[free]].ravel(),(dof.repeat(6,axis=1).ravel(),np.tile(dof,(1,6)).ravel())),shape=(len(v)*2,)*2).tocsc()
  F=np.zeros((len(v)*2,4))
  for i,(pos,k) in enumerate([(eye,0),(eye,1),((70,66.5),0),((70,66.5),1)]):
   idx=active&(np.linalg.norm(v-pos,axis=1)<2.4)
   F[2*np.flatnonzero(idx)+k,i]=1/idx.sum()
  F=F[ind]
  return (F*splu(Mat[ind,:][:,ind]).solve(F)).sum(0)
 base=solve(Polygon())
 return lambda holes:base/solve(holes)
if __name__=='__main__':
 score=testgrid(1.2); pool=[]
 for p in itertools.product([4.4,6.0,7.6],[2.6,3.8,4.8],[-1.35,.25,1.25],[6],[0,59,65]):
  cuts=make(*p);holes=s.union_all(cuts)
  try:ratio=score(holes)
  except RuntimeError:continue
  pool.append(dict(params=p,cut_mm2=holes.area,n=len(cuts),retained=ratio.tolist()))
 viable=[r for r in pool if min(r["retained"])>.46 and min(r["retained"][:2])>.52]
 print('viable',len(viable),len(pool),sorted(pool,key=lambda r:min(r['retained']))[-1],flush=True)
 candidates=sorted(viable or pool,key=lambda r:-r['cut_mm2'])
 fine=testgrid(.68)
 for r in candidates[:5]:
  r['fine']=fine(s.union_all(make(*r['params']))).tolist()
  print(r,flush=True)
 final=next((r for r in candidates[:5] if min(r['fine'])>.38 and min(r['fine'][:2])>.52),candidates[0])
 cuts=make(*final['params'])
 print('selected',final)
 (D/'screen.json').write_text(json.dumps(dict(selected=final,candidates=pool),indent=1))
 cutters=[tm.creation.extrude_polygon(x,6,engine='manifold').apply_translation([0,0,-1]) for x in cuts]
 m=tm.boolean.difference([part,*cutters],engine='manifold')
 path=D.parent/'models/face.stl';m.export(path);m=tm.load(path)
 assert m.body_count==1 and m.is_volume and m.is_watertight and np.max(abs(m.bounds-part.bounds))<.001
 print('ratio',m.volume/part.volume)
 from PIL import Image,ImageDraw
 im=Image.new('RGB',(1130,560),'white');dr=ImageDraw.Draw(im)
 for i,q in enumerate(paths+cuts):
  dr.polygon([(int(x*8+5),int(555-y*8)) for x,y in q.exterior.coords],fill=['#22404a','white'][i>0])
 for c in [Point(*eye).buffer(18.45),Point(31.59,42.93).buffer(7.8)]:
  dr.line([(int(x*8+5),int(555-y*8)) for x,y in c.exterior.coords],fill='#ffd975',width=4)
 im.save(D/'windows.png')
