from fastsearch import *
def grade(x):
 return max(-6,x[4])*9+max(0,x[5]-7)*6+x[7]*.003+max(x[6]-260,0)*.01+max(0,abs(x[2]+6)-26)*.2
if __name__=='__main__':
 rng=np.random.default_rng(53891)
 L=[.08,124,-47,-72,-39,13,-48,.22,124,-46,-71,-44,13,31,.8,124,-46,-71,-44,13,-37]
 H=[.23,312,47,34,52,17,48,.54,318,47,34,54,17,49,.8,290,50,34,54,17,46]
 STD=np.r_[.04,27,11,13,11,2,13,.06,24,10,14,14,1,5,.0,25,12,15,9,1,13]
 cand=sorted(read(THIS/'v3.json'),key=grade)[:18]
 with Pool(3,initializer=start)as pool:
  for j in range(11):
   profiles=np.array([x[1]for x in cand[:12]]).reshape(-1,21)
   s=rng.choice(len(profiles),size=69,replace=True)
   pop=profiles[s]+rng.normal(size=(len(s),21))*STD*max(.28,1-j/10)
   pop=np.clip(pop,L,H).reshape(-1,3,7)
   cases=[('prone',p,.001,.8) for p in pop];out=list(pool.imap(runfast,cases))
   cand=sorted(cand+out,key=grade)[:20]
   print(j,cand[0],flush=True);save(THIS/'v4.json',cand)
