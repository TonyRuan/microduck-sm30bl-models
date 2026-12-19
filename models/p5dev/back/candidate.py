from catch6 import *
restore()
a=np.load('terminal.npy')
for ix in [12,9,8,22]:
 z=a[a[:,0]==ix]
 if not len(z):continue
 z=z[np.argmin(z[:,8])]
 t=z[9:],int(z[1]),z[2],f'ec{ix}'
 record(t)
