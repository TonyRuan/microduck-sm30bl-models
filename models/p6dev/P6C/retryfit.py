from quick import *
def devrun(a,n=240):
 m,p,d=setupjob(a);pi=Controller(m,d);Z=[];Q=[];S=[]
 for t in range(n):
  u,k=pi.act(d)
  if a.get('drop_at',-1)<=t<a.get('drop_at',-1)+a.get('miss',0):u=d.ctrl.copy()
  z,s,q=step(m,p,d,[u],True);Z.append(z);Q.append(q);S.append(s)
 return np.vstack(S),np.vstack(Z),np.vstack(Q),pi,m,p,d
if __name__=='__main__':
 for k in ['ff','prone']:
  for miss in [0,6]:
   a=dict(case=k,lag=2,drop_at=110,miss=miss);s,z,q,pi,m,p,d=devrun(a)
   print(k,miss,np.where(z[:,0:4].max(1)>2)[0][:6],peak(z[2000:,6]),z[:,0:4].max())
   for i in (108,112,114,115,116,117,119,123,129,139,154,169,219,239):
    print(i,logpos(gravity(s)[i]*100),logpos(s[i,9:14]/RAD),logpos(s[i,17:22]/RAD))
