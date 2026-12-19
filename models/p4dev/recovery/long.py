import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from dense import *
def grade(x):
 return max(-5,x[4])*6+max(0,x[5]-7.2)*15+x[7]*.006+max(x[6]-260,0)*.008+max(0,abs(x[2]+5)-22)*.09+x[12]*.03+x[14]*36+max(0,-x[13]-32)*.15
if __name__=='__main__':
 rng=np.random.default_rng(555)
 prior=read(THIS/'v5.json')
 def gen():
  x=prior[rng.integers(len(prior))][1]
  x[2][0]=rng.uniform(.44,.72)
  a=list(x[2]);a[0]=rng.uniform(.75,1.)
  a[1]=rng.uniform(90,270);a[2]=rng.uniform(-44,30);a[3]=rng.uniform(-40,34);a[4]=rng.uniform(-10,45);a[5]=16;a[6]=rng.uniform(33,48)
  b=[1.25,rng.uniform(70,180),-8,14,35,12,rng.uniform(10,46)]
  return x+[a,b]
 with Pool(3,initializer=start)as pool:
  cand=sorted(pool.map(runfast,[('prone',gen(),.001,1.26)for i in range(360)]),key=grade)[:20]
  for q in cand[:4]:print(q[2:])
  save(THIS/'v7.json',cand)
