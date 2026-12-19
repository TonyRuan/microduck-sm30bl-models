import numpy as np
O=np.array([52.85902,0,218.247952])
def point(q,P):
 x,y,z=np.array(P)-O;t=np.deg2rad(q)
 return O+np.array([x*np.cos(t)-z*np.sin(t),y,x*np.sin(t)+z*np.cos(t)])
def calc(q,P,F):
 p=point(q,P);d=F-p;x,y,z=p-O
 return np.linalg.norm(d),float(np.cross(p-O,d/np.linalg.norm(d))[1]*-1)
def table(P,F):
 r=np.array([calc(q,P,F)for q in [17,0,-25,-35,-45,-53,-55]])
 L=r[:,0];h=r[:,1];k=.48*500/((L[5]-L[2])*h[5])
 print(P,'->',F, 'k',round(k,3), 'L',np.round(L,1), 'arm',np.round(h,1),'torque',np.round(2*h*k/1000*np.maximum(0,L-L[2]),3))
if __name__=='__main__':
 for x in [[18,-9,285],[22,-9,263],[25,-9,237]]:
  for y in [[-50,-8,230],[-26,-8,236],[-6,-8,238],[15,-8,234],[-50,-8,242]]:
   table(x,y)
