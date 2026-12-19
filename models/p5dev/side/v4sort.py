from v4pars import *
M=build(XML);G=Guard(groups=True)
scenarios=[('fr',0),('fr',11),('fr',None),('right',None)]
all_d=[initial(M,c,j)[0] for c,j in scenarios]
for j in range(10):
 pc=prepare(j);records=np.loadtxt('react1.log');z=records[np.argsort(records[:,2])[j],-13:]
 for h,d in enumerate(all_d):
  o,v=measure(M,d,z)
  bad=False
  if h<2 and v[0]<10:
   for x in o[::18,:22]:
    hit=G.contacts(x)
    if hit:bad=hit[0];break
  print(j,h,*np.round(v[[0,1,2,3,4,8,9]],4),bad,flush=True)
