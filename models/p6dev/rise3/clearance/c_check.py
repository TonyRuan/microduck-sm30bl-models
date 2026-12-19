from pathlib import Path
import sys
K=Path(__file__).resolve().parents[1]/'P6C'
sys.path.insert(0,str(K))
from utils import *
from recovery import Controller
A={a['tag']:a for a in gen(61720317,8)+nom()}
def check(k):
 a=A[k];m,p,d=setupjob(a);pi=Controller(m,d)
 for i in range(330):
  if pi.phase=='roll' and i-pi.start==46:break
  u,st=pi.act(d);step(m,p,d,u)
 else:print('skip',k);return
 v=pi.seq.copy();r=[]
 for start,mag in ((48,0),(48,-2),(48,-3.5),(48,-5),(46,-3.5),(50,-2)):
  u=v.copy();u[:,8]+=np.interp(np.arange(len(v)),[start-1,start+2,start+6,start+9],[0,mag,mag,0])*RAD
  w=copy.copy(d);z,s,q=step(m,p,w,np.clip(u[46:110],pi.lo,pi.hi),True)
  e=q[:,7:]/RAD;g=gravity(s);r.append([e[:,7].min(),e[:,7].argmin()/20+46,e[:,8].min(),e[:,8].max(),e[:,1].max(),g[1,2],s[1,14]/RAD,*g[-1,:2],max(np.convolve(z[:,6],np.ones(5)*.2,'valid')),z[:,:4].max()])
 print(k,pi.trim,np.array(r).round(2),flush=True)
if __name__=='__main__':
 with Pool(2)as p:p.map(check,['back7','fr0','fr1','fl4','fb','fr','fl','fb1','fb3','fr4','right0','right4'])
