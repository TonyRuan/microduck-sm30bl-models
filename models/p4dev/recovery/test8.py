from popt import *
if __name__=='__main__':
 args=[(i,14,0,w,0,.001)for i in range(16)for w in (235,)]
 with Pool(3)as pool:
  out=list(pool.imap(one,args));save(ROOT/'r8.json',out)
  for q in out:print(q)
