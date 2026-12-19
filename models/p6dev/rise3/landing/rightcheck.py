from right import *
def check(idx):
 k='fr';u=tuned(idx)
 rows=[]
 for i in [23]+list(range(15,23))+list(range(15)):
  m,p,d=setupjob(data(k)[i]);z,t,q=step(m,p,d,u,True);Q=q[:,7:]/RAD
  h=max(np.convolve(z[:,6],np.ones(5)/5,'valid'));b=max(np.convolve(z[:,4:8].sum(1),np.ones(5)/5,'valid'))
  rows.append([h,b,z[:,:4].max(),Q[:,10].max(),-Q[:,0].min(),-Q[:,7].min(),Q[:,8].max(),-Q[:,8].min(),z[:,8].max(),*gravity(t)[-1]])
  np.savez('aud/rt'+str(idx)+'_'+str(i)+'.npz',qpos=q[:1000])
  if i==22 or i==14:
   print(idx,len(rows),' '.join('%.2f'%x for x in np.max(rows,axis=0)),np.mean(rows,0).round(3),flush=True)
if __name__=='__main__':
 for arg in sys.argv[1:]:check(int(arg))
