from base import *
def pad(side,x=147,z=336,r=6,lo=59,hi=69):
 toe=M.cylinder(hi-lo,r,r,72).rotate([90,0,0]).translate([x,hi,z])
 ru=box([130,lo,344.5],[138,hi,348.3])
 # angled arc, outer point
 return ((toe+box([139.8,lo,342.8],[140.2,hi,346.7])).hull()+(ru+box([140,lo,343.8],[144.4,hi,347.7])).hull()+box([141,lo,339],[147,hi,346])).scale([1,side,1])
if __name__=='__main__':
 L=solid(mesh('lower_bill'));F=solid(mesh('face')); 
 for side in (1,-1):
  key='head_L' if side==1 else 'head_R'; S=solid(mesh(key))
  print('old nominal gap',L.min_gap(S,10),(L^S).volume())
  for z in [333,334,335,336,337,338]:
   P=pad(side,z=z)
   print(key,z,round(P.min_gap(L,12),3),round((P^L).volume(),3),round(P.min_gap(F,12),3),round((P^S).volume(),2),round((P-S).volume()*.00127,2))
