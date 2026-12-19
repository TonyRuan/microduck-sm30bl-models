import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))

from dense import *
def grade(x):
 return max(-5,x[4])*6+max(0,x[5]-7.2)*15+x[7]*.004+max(x[6]-260,0)*.005+max(0,abs(x[2]-8)-22)*.12+x[12]*.08+x[14]*10+max(0,-x[13]-50)*.08
if __name__=='__main__':
 rng=np.random.default_rng(562)
 L=[.08,112,-44,-68,-40,13,-46,.22,110,-44,-66,-38,13,-45,.70,100,-46,-66,-43,12,-39]
 H=[.23,360,41,34,52,18,48,.54,340,38,34,50,18,48,.70,290,42,34,48,18,48]
 STD=np.r_[.05,47,13,16,11,2,18,.07,45,14,17,15,1,16,.0,35,14,17,11,1,15]
 with Pool(3,initializer=start)as pool:
  profiles=rng.uniform(L,H,(350,len(L))).reshape(-1,3,7)
  cand=sorted(pool.map(runfast,[('prone',p,.001,.7)for p in profiles]),key=grade)[:25]
  for j in range(14):
   profiles=np.array([x[1]for x in cand[:13]]).reshape(-1,21)
   s=rng.choice(len(profiles),size=90,replace=True)
   rngcut=rng.integers(1,21,len(s));t=rng.integers(0,len(profiles),len(s))
   pop=np.where(np.arange(21)[None,:]<=rngcut[:,None],profiles[s],profiles[t])
   pop+=rng.normal(size=(len(s),21))*STD*max(.20,1-j/14)
   pop=np.clip(pop,L,H).reshape(-1,3,7)
   cases=[('prone',p,.001,.7)for p in pop];out=list(pool.imap(runfast,cases))
   cand=sorted(cand+out,key=grade)[:20]
   print(j,grade(cand[0]),cand[0][2:],flush=True);save(THIS/'v5.json',cand)
