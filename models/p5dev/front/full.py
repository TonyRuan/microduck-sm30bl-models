from cand import *
def test(p,c,cap=190,extra=140):
 d,U=replay(p,c)
 d0=start(c)[0]
 seq=slew(d,np.tile(st,(extra,1)),cap)
 A=np.array([*U,*seq])
 z,t=step(d0,A,True)
 return d0,A,z,t,len(U)
if __name__=='__main__':
 for f,c in [('f1','prone'),('f2','ff')]:
  p=read(f+'.json')
  d,A,z,t,n=test(p,c)
  print(f,c,n,details(d).round(1),'z',z.round(3),'contacts',contacts(d),flush=True)
  print('ang',np.round(ang(t)[n*20::200],1),'max over',np.argmax(t[:,62]),'CAD risk sample',np.argmax(t[:,64]),flush=True)
  np.save(f+'.npy',t[:,:22]);np.save(f+'U.npy',A[:n+18])
