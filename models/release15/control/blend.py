from adjust import *
def blend():
 y=collect(read('sens.json'),3)
 valid=sorted([u for u in y if min(v['sec']for v in u)==10],key=lambda u:sum(score(v)for v in u))
 vals=[(u[0]['id'], np.array(u[0]['ctrl'])-R)for u in valid[:18]]
 print([i for i,d in vals])
 gen=np.random.default_rng(6003)
 vs=[R+x for i,x in vals[:8]]
 while len(vs)<72:
  u=R.copy();candidates=gen.choice(len(vals),size=int(gen.integers(2,7)),replace=False)
  for i in candidates:
   d=vals[i][1]
   u[abs(d)>0]=R[abs(d)>0]+d[abs(d)>0]*gen.choice([.5,1,1,1.5])
  u[5]=max(.020,u[5])
  if not any(np.array_equal(u,v) for v in vs):vs.append(u)
 sample(vs,'mix.json',[(1,0),(1,10),(.85,0)],450)
def best():
 y=collect(read('mix.json'),3)
 valid=sorted([u for u in y if min(v['sec']for v in u)==9],key=lambda u:sum(score(v,450)for v in u))
 for u in valid[:12]:print(u[0]['id'],callback(u))
 vs=[u[0]['ctrl']for u in valid[:14]]
 sample(vs,'multi.json',sc)
if __name__=='__main__':
 if len(sys.argv)==1:blend()
 else:best()
