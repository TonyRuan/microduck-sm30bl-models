from utils import *
from recovery import Controller
def run(a):
 m,p,d=setupjob(a);pi=Controller(m,d);Z=[];Q=[];S=[]
 for t in range(925):
  u,k=pi.act(d)
  if a.get('drop_at',-1)<=t<a.get('drop_at',-1)+a.get('miss',0):u=d.ctrl.copy()
  z,s,q=step(m,p,d,[u],True);Z.append(z);Q.append(q);S.append(s)
  if pi.abort or (pi.phase=='hold' and pi.t-pi.start>=28):break
 q=np.vstack(Q);s=np.vstack(S);z=np.vstack(Z)
 g=gravity(s);h=q[:,7:]/RAD;ii=np.flatnonzero(h[:,2]>30);r=np.where(h[:,2]>30,h[:,1],-10)
 from core import metrics
 ok=metrics(m,d)[0]<.087 and np.min(z[-1,4:6])>3
 flag=lambda b:str(b)
 return [a['tag'],'ok'if ok else 'X',t,pi.retries,round(peak(z[:2000,6])),round(peak(z[2000:,6])),*np.round([z[:,0:4].max(),h[:,7].min(),h[:,8].max(),r.max(),z[:,8].max()],2),','.join(x['choice']for x in pi.log),logpos(g[-1]*100)]
if __name__=='__main__':
 from run import cases
 AA=[]
 for k in sys.argv[1:]:AA+=cases(k)
 with Pool(4)as p:
  for k in p.imap(run,AA):print(*k,flush=True)
