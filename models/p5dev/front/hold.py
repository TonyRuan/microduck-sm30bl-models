from cand import *
def batch(f,c):
 q=read(f)
 d,U=replay(q,c)
 print('current',details(d))
 for a in [12,24,36,48,60]:
  for k in [23,32,41]:
   des=make(np.array([-51,k,a,-50,48]))
   data=copy.copy(d);S=slew(data,np.tile(des,(48,1)),240)
   z,t=step(data,S,True)
   print(a,k,details(data)[:6].round(1),np.round(z[[0,3,4,6]],2),ang(t)[::200].round(1))
if __name__=='__main__':batch(sys.argv[1],sys.argv[2])
