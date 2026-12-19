from clearance import *
for j,deg in [(5,[-65,-60,-57,-55,-53,-50,-45,-40,-35,-25,0,10,16,17,18,20]),(6,[-60,-55,0,53,55,58,60]),(2,[-65,-60,-55,-54,-53,-50,-48,0,75,83,86,90])]:
 for a in deg:
  q=np.zeros(15);q[j]=np.deg2rad(a);print(g.joints[j],a,g.contacts(q)[:4],flush=True)
