from utils import *
def track(a):
 m,p,d=toturn(a);v=swing(a['case'],d)
 z,s,q=step(m,p,d,v)
 t=gravity(s);g=t[-1]
 return (a['tag'],g[0],*np.round(np.r_[t[32],t[42],t[55],t[62],s[:,8].max()/RAD/100],3))
if __name__=='__main__':
 t=time.time();O=list(filter(rolling,scenarios()+nom()+dev()))
 with Pool(4)as p: 
  for k in p.imap(track,O):print(*k,flush=True)
 print(time.time()-t)
