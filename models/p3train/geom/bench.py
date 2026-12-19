from cadcheck import *
from reference import stand
st=time.time();g=Guard(groups=True)
print('loaded',time.time()-st,len(g.objects),len(g.surface))
q=np.deg2rad(stand);print('stand',g.contacts(q));R,t=g.fk(np.tile(q,(100,1)))
for grp,far in itertools.product([False,True],[False,True]):
 g.groups=grp;st=time.time()
 for r,y in zip(R,t):g._check(r,y,far)
 print(grp,far,len(g.pairs(r,y,far)[0]),(time.time()-st)*10)
