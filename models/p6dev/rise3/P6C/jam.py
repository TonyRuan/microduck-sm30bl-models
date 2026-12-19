from retryfit import *
from run import cases
aa=cases('wide')
def seed(a):
 m,p,d=setupjob(a);pi=Controller(m,d);X=[]
 for t in range(780):
  u,k=pi.act(d)
  if k.endswith('rise') and pi.t-pi.start==17:
   return (a,d.qpos.copy(),d.qvel.copy(),d.qacc_warmstart.copy(),d.ctrl.copy(),pi.press.fold,np.vstack(X))
  step(m,p,d,[u]);X.append(u)
 return None
def reload(row):
 a,x,v,w,c,fold,u=row;m,p=plant(a);d=mj.MjData(m);d.qpos[:]=x;d.qvel[:]=v;d.qacc_warmstart[:]=w;d.ctrl[:]=c;return m,p,d
from brace import Brace
def examine(row):
 m,p,d=reload(row);b=Brace();dd=copy.copy(d);a=row[0];xs=[];allz=[]
 for t in range(16,90):
  v=b.step(d,t,U['rise'][t]);z,s,q=step(m,p,d,[v]);xs.append(s[0]);allz.append(z)
 q=np.vstack(xs);z=np.vstack(allz)
 return [a['tag'],a['g'],a['lag'],round(a['ratio'],2),round(z[:,:4].max(),2),*np.round(row[1][[9,12,13]]/RAD,1),np.round(q[[5,9,13],13]/RAD,1),np.round(gravity(q)[[12,43,73],0],3)]
if __name__=='__main__':
 import pickle
 with Pool(4) as p:
  rows={x[0]['tag']:x for x in p.imap(seed,aa)if x}
  pickle.dump(rows,open('jam.pkl','wb'))
  for row in p.imap(examine,rows.values()):print(*row)
