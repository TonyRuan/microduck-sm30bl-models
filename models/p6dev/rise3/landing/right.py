from check import *
def tuned(idx):
 j=idx%1000
 u=candidate('fr',j)
 y=[.7,1.3,2.3,3.5][(idx//1000)%10]
 q=[1.,.5,0.][(idx//10000)%10]
 u[:,7]+=RAD*np.interp(np.arange(100),[8,12,17,20],[0,y,y,0])
 a=np.interp(np.arange(100),[17,22,25,30],[0,1,1,0])
 u[:,10]-=a*RAD*np.where(j==545,8,9)
 u[:,11]-=q*a*RAD*(2 if j==545 else 5)
 for i in range(6,35):u[i]=u[i-1]+np.clip(u[i]-u[i-1],-7.55*RAD,7.55*RAD)
 return u
def comp(items):
 idx,i=items;k='fr'
 u=tuned(idx);d=copy.copy(initial(k,i));m,p=plant(data(k)[i]);z,t,q=step(m,p,d,u[6:33],True);Q=q[:,7:]/RAD
 return [max(np.convolve(z[:,6],np.ones(5)/5,'valid')),max(np.convolve(z[:,4:8].sum(1),np.ones(5)/5,'valid')),z[:,:4].max(),Q[:,10].max(),-Q[:,0].min(),-Q[:,7].min(),Q[:,8].max(),-Q[:,8].min(),z[:,8].max(),*gravity(t)[-1]]
def sweep():
 for idx in [j+1000*y+10000*q for q in range(2)for j in (545,580)for y in range(4)]:
  vals=np.array([comp((idx,i))for i in [23,15,16,17,18,19,20,21,22,0,14]])
  print(idx,' '.join('%.2f'%x for x in vals.max(0)[:9]), vals.mean(0)[9:].round(2),flush=True)
if __name__=='__main__':sweep()
