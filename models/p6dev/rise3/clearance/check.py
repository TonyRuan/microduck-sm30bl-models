from search import *
def checkjob(k):
 xs=np.load('xb.npy')[-110:]
 return runone((k,xs))
if __name__=='__main__':
 xs=np.load('xb.npy')[-110:]
 C=cases[:7]+['fb6'];print(C)
 with Pool(2)as p:
  r=np.array(p.map(checkjob,C)).transpose(1,0,2)
  np.save('check.npy',r)
  loss=r[:,:,0].mean(axis=1)+.4*r[:,:,0].max(axis=1)
  for j in np.argsort(loss)[:5]:
   print(j,loss[j].round(1),r[j].mean(0).round(2),r[j,:,1].round(2),r[j,:,7].round(2),flush=True)
