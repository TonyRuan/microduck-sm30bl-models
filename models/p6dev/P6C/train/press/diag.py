from seeds import *
inds=sorted(int(f.stem) for f in here.glob('init/*.npz'))
def proc(i):
 z,t=loadtrace(i);g=gravity(t);ft=np.convolve(z[:,6],np.full(5,.2),'valid')
 return np.r_[i,g[0,:2],g[-1,:2],ft.max(),ft.argmax()/20,z[:,:4].max(),g[[40,50,60,70,80,90,100,110,120],0]]
if __name__=='__main__':
 a=np.array([proc(i)for i in inds])
 print('total',len(a),'fails',sum(abs(a[:,3]-.21)>.1))
 for row in a:
  i=int(row[0])
  if i<8 or abs(row[3]-.21)>.1 or row[5]>120:
   print(i,jobs[i]['case'],np.round(row[1:],2))
 p=np.load(here/'init'/'0.npz')
 print('nominal')
 z,t=p['z'],p['t'];g=gravity(t)
 for j in range(0,120,4):print(j,np.r_[g[j,0],t[j,26],t[j,9:14]/RAD,z[j*20:j*20+20,4:8].max(0),z[j*20:j*20+20,:4].max()].round(2))
 print('95pct',np.percentile(a[:,5],[50,90,95,100]))
