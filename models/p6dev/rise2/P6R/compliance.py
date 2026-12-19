"""One-factor sensitivity on the 64 held-out scenarios. Motion policy unchanged."""
from run import *
def test(a):
 from recovery import Controller
 evaluate.Controller=Controller
 return evaluate.run(dict(a,seat=True,tuned=True,K=255.))
if __name__=='__main__':
 with Pool(6)as p:res=p.map(test,cases('paired'),chunksize=1)
 save(H/'data/K255.json',res)
 print('K=255',sum(x['getup']for x in res),len(res))
