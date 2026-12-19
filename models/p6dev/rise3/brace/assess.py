from rank import *
from brace import Brace,adjustment,reference,tuned
def do(idx,delta=adjustment,gains=tuned,full=False):
 m,p,d=loadinit(idx);b=Brace(delta,gains)
 states=[];loads=[];commands=[];poses=[]
 n=160 if full else 129
 for i in range(n):
  v=b.step(d,i,R0[i]if i<len(R0)else m.key_ctrl[0])
  z,t,q=step(m,p,d,v,full)
  states.append(t[0]);loads.append(z);commands.append(v);poses.append(q)
 t=np.array(states);z=np.vstack(loads);g=gravity(t)
 peak=np.convolve(z[:,6],np.full(5,.2),'valid')
 if full:np.savez(here/'trace'/f'{idx}.npz',qpos=np.vstack(poses))
 return [idx,peak.max(),peak.argmax()/20,z[:,:4].max(),z[:,8].max(),z[:,11].max(),g[70,0],t[70,26],g[-1,0],t[-1,26],g[-1,1],z[:,10].sum(),np.abs(np.diff(commands,axis=0)).max()/RAD,np.max(abs(g[98:,0]-.212)),np.linalg.norm(t[-1,22:25]),np.linalg.norm(t[-1,25:28])]
def run(idx):
 return do(idx,full=idx<72)
def stats(y):
 print('n',len(y))
 for i,j in enumerate(['idx','peak','time','stop','speed','sec','g70','v70','final','w','roll','work','step','err98','vel','gyro']):
  if i==0:continue
  print(j,np.percentile(y[:,i],[0,10,50,90,99,100]).round(3))
 for x in y:
  if abs(x[8]-.21)>.08 or x[1]>120 or x[3]>2.3 or x[-1]>.45:
   print('risk',x.round(2))
if __name__=='__main__':
 (here/'trace').mkdir(exist_ok=True)
 with Pool(3)as pool:
  rows=[]
  for j,x in enumerate(pool.imap(run,inds)):
   rows.append(x)
   if j==63:stats(np.array(rows));print('DEV')
  stats(np.array(rows));np.save('assess',rows)
