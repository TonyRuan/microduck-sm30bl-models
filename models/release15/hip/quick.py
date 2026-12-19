from utils import *
def setup():
 mat=tm.load(D/'cad/trunk.stl');check15.add(g,'trunk',0,mat)
 return g.objects[si]
if __name__=='__main__':
 fresh=setup()
 for i,k in enumerate(keys):
  for label,j in [('F03',k),('rear',g.names.index(sides[i]+'_hip_roll/rear_plugs'))]:
   obj=g.objects[j]
   for hor in (4,5,5.98,6,7,8):
    low=99;ang=None
    for r in range(-11,12,2)if label=='F03'else [0]:
     y=hor*(-1)**i*(1 if label=='F03'else -1)
     obj.setTransform(eff(i,y,r));a,p=distance(obj,fresh)
     if a<low:low=a;pts=p;ang=r
    print(i,label,y,ang,round(low,3),pts.round(2).tolist(),flush=True)
