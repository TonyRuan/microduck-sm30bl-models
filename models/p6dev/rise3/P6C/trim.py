import numpy as np
def correction(x):
 t=np.arange(140);A=np.stack([np.interp(t,[37,44,53,61,74],w)for w in np.eye(5)[1:-1]],1)
 idx=[0,1,2,3,4,5,6,11,12,13];out=np.zeros((140,15))
 out[:,idx]=(A@x.reshape(3,len(idx)))*[2,3,5,4,4,4,5,2,4,4]
 return out*np.pi/180
