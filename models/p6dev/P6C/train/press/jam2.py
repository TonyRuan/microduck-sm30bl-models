from assess import *
u=R0.copy();u[:,2:7]+=adjustment;u[:,12:15]-=adjustment[:,:3]
xgrid=[(axis,s,mag) for axis in range(5) for s in [13,16,18,20,21] for mag in [-2.,2.,-4.,4.]]
def get(style):
 axis,s,mag=style
 x=np.zeros_like(u);x[:,axis+2]=np.interp(np.arange(len(x)),[s-1,s+2,s+5,s+9],[0.,1.,1.,0.])*RAD*mag
 if axis<3:x[:,axis+12]=-x[:,axis+2]
 return x
def test(inp):
 idx,styles=inp;m,p,d=loadinit(idx);step(m,p,d,R0[:13]);res=[]
 for style in styles:
  vv=u+get(style)
  z,t,q=step(m,p,copy.copy(d),vv[13:45])
  head=np.convolve(z[:,6],np.ones(5)*.2,'valid').max()
  res.append([t[19,12]/RAD,gravity(t)[-1,0],head,z[:,8].max(),z[:,:4].max()])
 return res
if __name__=='__main__':
 with Pool(3)as pool:
  y=np.array(pool.map(test,[(i,xgrid)for i in (91,88,136)]))
  for j in np.argsort(y[0,:,0])[:16]:print(xgrid[j],y[0,j].round(2),y[1:,j,0].round(2),round(y[:,j,2].max(),2))
