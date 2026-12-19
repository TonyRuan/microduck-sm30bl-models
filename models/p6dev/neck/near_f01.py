from build import *
m=tm.load(D/'assets/body_R.stl')
s=body('neck_pitch/F01_fixed_saddle')
q=np.zeros(15);q[5]=np.deg2rad(17)
r,t=g.fk(q)
s.vertices=s.vertices@r[0,6].T+t[0,6]
for name,M in [('S',s),('M',m)]:
 v=M.vertices
 print(name,v[((v[:,0]>31)&(v[:,1]>-31)&(v[:,1]<-24)&(v[:,2]<211)&(v[:,2]>203))].round(3)[:40])
 for y in [-27.1,-27.3,-27.7,-28.4]:
  sec=M.section([0,1,0],[0,y,0])
  if not sec:continue
  for line in sec.discrete:
   from shapely.geometry import LineString
   ln=np.array(LineString(line[:,::2]).simplify(.03).coords)
   ln=ln[(ln[:,0]>30)&(ln[:,1]>198)&(ln[:,1]<219),:]
   if len(ln):print(y,' '.join('%0.2f,%0.2f'%tuple(q)for q in ln))
