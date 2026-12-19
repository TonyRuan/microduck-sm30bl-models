from core import *
m=load();rng=np.random.default_rng(592)
def estimate(rows):
 th,p,k,n,h=rows.T*RAD
 # complex numbers x+iz rotated about +y
 X=[0]*17;rot=[None]*17;rot[1]=np.exp(-1j*th);C=[0]*17
 def x(z):return z[0]+1j*z[2]
 for j in range(1,17):
  par=m.body_parentid[j]
  if j>1:
   X[j]=X[par]+x(m.body_pos[j])*rot[par]
   rot[j]=rot[par]*np.exp(-1j*{4:p,5:-k,6:-th-p+k,7:-n,8:h,14:p,15:-k,16:-th-p+k}.get(j,0))
  C[j]=X[j]+x(m.body_ipos[j])*rot[j]
 w=m.body_mass;tot=w.sum()
 cm=sum(w[i]*C[i]for i in range(1,17))/tot
 sole=X[6]+x(m.site_pos[1])
 def moment(j,f,foot):
  grav=sum(w[i]*(C[i]-X[j]).real for i in range(j,f+1))
  return 9.80665*(grav-(tot/2*(cm-X[j]).real if foot else 0))
 u=np.column_stack([moment(i,6,True)for i in [4,5,6]]+[moment(i,11,False)for i in [7,8]])
 return np.column_stack([abs(u).max(1), (cm-sole).real*1000,-sole.imag*1000,u])
def search(tilt,N=45000):
 q=rng.uniform([-52,-84,-52,-51],[64,39,14,51],(N,4))
 rows=np.column_stack([np.full(N,tilt),q]);r=estimate(rows);a=-tilt-q[:,0]+q[:,1]
 ok=(a>=-52)&(a<=73)&(1.23*q[:,2]-q[:,3]<58)&(abs(r[:,1])<31)&(r[:,2]>89)
 s=r[:,0]+.004*abs(r[:,1])+np.maximum(0,125-r[:,2])*.005;s[~ok]=1e3
 top=s.argsort()[:24];return np.column_stack([rows[top],s[top],r[top]])
if __name__=='__main__':
 print(estimate(np.array([[-12.7,-27.9,-36.9,-6.6,-.3]])))
 rec={}
 for t in range(-80,61,5):
  z=search(t);rec[str(t)]=z
  if t%10==0:print(t,np.round(z[0,:9],2))
 save(D/'logs/static.json',rec)
