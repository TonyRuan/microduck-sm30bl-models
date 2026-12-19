from assess import *
from jam2 import get
def alt(idx):
 delta=adjustment+get((4,16,-3.))[:,2:7]
 return do(idx,delta=delta)
if __name__=='__main__':
 with Pool(3)as pool:
  rows=[]
  order=[91,88,136,21,26,28,30,149,99,75,189];jj=order+[i for i in inds if i not in order]
  for j,x in enumerate(pool.imap(alt,jj)):
   rows.append(x)
   if j in (10,70):stats(np.array(rows))
  stats(np.array(rows));np.save('alter',rows)
