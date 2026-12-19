from utils import *
from brake import Brake
from run import cases
from recovery import Controller
def trial(k):
 a=next(a for a in cases(k[0])if a['tag']==k[1]);j=read(pathlib.Path('out')/(k[0]+'_new')/(k[1]+'.json'))
 start=next(v['t']for v in j['selection'] if v['choice']=='rise')
 m,p,d=setupjob(a);zz=np.load(pathlib.Path('out')/(k[0]+'_new')/(k[1]+'.npz'))
 u=zz['ctrl'];step(m,p,d,u[:start+90]);v=np.vstack([u[start+90:start+140],np.tile(m.key_ctrl[0],(100,1))])
 vals=[]
 for gain in [0,.35,.55,.7,.85,1.,1.2]:
  w=copy.copy(d);br=Brake();br.choice=2
  vb=v.copy()
  for i in range(50):
   ur=br.step(w,i+90,v[i]);vb[i]+=gain*(ur-v[i])
  z,s,q=step(m,p,w,vb);g=gravity(s)
  vals.append([gain,g[-1,0],g[20:,0].max(),g[20:,0].min(),peak(z[:,6]),z[:,:4].max()])
 return k,np.round(vals,3)
if __name__=='__main__':
 for k in [('unseen','prone7')]:print(trial(k))
