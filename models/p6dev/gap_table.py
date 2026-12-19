from clearance import *
header=['物理屈髋绝对角 °'];allrows=[]
angle=np.array([0,30,45,55,60,65,68,70,71,72,73,74,75,76,77,78,79,80,81,82,83,84,85,85.5,86,86.1,86.2,86.5])
allrows.append(angle)
for side,j,s in [('left',2,1),('right',12,-1)]:
 for n in ['F01_fixed_saddle','REF_SM30BL_case']:
  i,k=g.names.index(side+'_roll_pitch'),g.names.index(side+'_hip_pitch/'+n)
  header.append(side+' '+n+' (mm)')
  vals=[]
  for x in angle:
   q=np.zeros(15);q[j]=np.deg2rad(x*s);R,t=g.fk(q)
   for l in (i,k):g.objects[l].setTransform(fcl.Transform(R[0,g.node[l]],t[0,g.node[l]]))
   A,B=g.objects[i],g.objects[k]
   vals.append('相交' if fcl.collide(A,B,fcl.CollisionRequest(),fcl.CollisionResult()) else round(fcl.distance(A,B,fcl.DistanceRequest(),fcl.DistanceResult()),5))
  allrows.append(vals)
with (here/'gap_table.csv').open('w',encoding='utf-8-sig')as f:
 w=csv.writer(f);w.writerow(header);w.writerows(zip(*allrows))
