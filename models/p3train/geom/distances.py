from cadcheck import *
from reference import stand
g=Guard()
R,t=[z[0]for z in g.fk(np.deg2rad(stand))];a,b=g.pairs(R,t,False,.5)
trans=[fcl.Transform(x,y)for x,y in zip(R,t)]
for j,X in enumerate(g.objects):X.setTransform(trans[g.node[j]])
v=[];st=time.time()
for x,y in zip(a,b):
 q=time.time();d=fcl.distance(g.objects[x],g.objects[y]);v.append((d,g.names[x],g.names[y],1e3*(time.time()-q)))
print(len(v),time.time()-st);print(*sorted(v)[:24],sep='\n');print(*sorted(v,key=lambda z:-z[-1])[:7],sep='\n')
