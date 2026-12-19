"""Recreate frozen controls from the saved optimization checkpoints."""
from soften import *
def actions():
 x=np.load(root/'soft.npz')['xs']
 out=C.copy()
 out['swing']=soft(S,x[118])
 out['profiles']=C['profiles']+np.vstack((np.zeros((1,15)),soft(S,x[42])-S))[None,:,:]
 return out
if __name__=='__main__':
 a=actions()
 with np.load(root.parent/'data/control.npz')as archive:
  print('maximum discrepancy in radians')
  for k,v in a.items():
   diff=np.max(abs(archive[k]-v))
   print(k,diff);assert diff<1.e-10
