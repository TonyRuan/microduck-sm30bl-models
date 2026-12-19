from utils import *
def prep(a):
 m,p,d=toturn(a);u=swing(a['case'],d)
 z,s,q=step(m,p,d,u[:38]);g=gravity(s)
 return a,u,d.qpos.copy(),d.qvel.copy(),d.qacc_warmstart.copy(),d.ctrl.copy(),np.r_[fwd(s[37,3:7]),s[37,25:28]]
def restore(row):
 a,u,x,v,w,c,r=row
 m,p=plant(a);d=mj.MjData(m);d.qpos[:]=x;d.qvel[:]=v;d.qacc_warmstart[:]=w;d.ctrl[:]=c;return m,p,d
def test(a):
 m,p,d=toturn(a);res=[]
 for typ in ('left','swing','profile'):
  dc=copy.copy(d)
  y=0
  if typ=='left':
   z,s,q=step(m,p,dc,U['left'][100:]);y=peak(z[:,6])
  g=fwd(dc.qpos[3:7]);u=swing(a['case'],d) if typ=='profile' else U['swing'];z,s,q=step(m,p,dc,u)
  res+= [round(-g[2],2),round(max(y,peak(z[:,6]))),round(gravity(s)[-1,0],2),round(s[:,8].max()/RAD,1),round(min(s[:,7])/RAD,1)]
 return a['tag'],np.round(res,2).tolist()
if __name__=='__main__':
 import pickle
 A=list(filter(rolling,scenarios()+nom()+dev()))
 with Pool(4)as p:
  items=list(p.imap(prep,A))
  pickle.dump(items,open('warm.pkl','wb')); print('cached')
  for k in p.imap(test,[a for a in A if a['case']=='back']):print(*k,flush=True)
