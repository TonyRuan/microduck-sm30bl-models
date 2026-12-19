from build import *
def run():
 data={}
 for s,sign in [('left',1),('right',-1)]:
  T=tr.load(D/f'cad/{s}_thigh.stl');S=tr.load(D/f'cad/{s}_shin.stl')
  A=make(T.vertices,T.faces);B=make(S.vertices,S.faces)
  C=solid(T);E=solid(S).transform(np.column_stack((R,t)))
  B.setTransform(fcl.Transform(R,t));q=fcl.DistanceResult()
  gap=fcl.distance(B,A,fcl.DistanceRequest(enable_nearest_points=True),q)
  u,v=q.nearest_points
  def out(a,b):
   p=(a-t)@R
   return dict(shin_zero=p,shin_limit=a,thigh=b,gap_mm=np.linalg.norm(a-b),error=[tr.proximity.closest_point(T,[b])[1][0],tr.proximity.closest_point(S,[p])[1][0]])
  zones=[]
  for x,y in [(-20.,90.1),(-22.,91.),(-18.,89.8),(-20.,89.6)]:
   e=E.ray_cast([x,y*sign,115],[x,y*sign,100]);c=C.ray_cast([x,y*sign,108],[x,y*sign,120])
   if len(e)and len(c):zones.append(out(np.array(e[0].position),np.array(c[0].position)))
  data[s]=dict(limit_deg=sign*50.,nearest=out(u,v),plane=zones)
  print(s,gap, data[s]['nearest'],zones[:1])
 save(D/'points.json',data)
run()
