from test import *
a=tm.load(A);s=shape(a)
cut=shape(cutter(18,.8));b=asmesh(s-cut)
for tag,m in [('stock',a),('new',b)]:
 print(tag)
 for y in [-21.5,-22.5,-23.5,-24.5,-25.5,-26.5,-27.5,-28.4]:
  print('y',y)
  sec=m.section([0,1,0],[0,y,0])
  for ln in sec.discrete:
   from shapely.geometry import LineString
   ln=np.array(LineString(ln[:,::2]).simplify(.03).coords)
   ln=ln[(ln[:,0]>27)&(ln[:,1]>220),:]
   if len(ln):print(' '.join('%0.2f,%0.2f'%tuple(q)for q in ln))
print('registration')
p=tm.load(B)
print(tm.registration.procrustes(a.triangles_center,p.triangles_center,reflection=False,scale=False)[2])
