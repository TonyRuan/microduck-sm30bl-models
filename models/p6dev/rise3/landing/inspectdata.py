from engine import *
from recovery import U
import csv
R0=R.parent
J=dev()+gen(61720317,8)+[dict(case=k)for k in POSES]
def test(k):
 j=[a for a in J if a['case']==k];m=cached(235)
 print('ctrl',np.rint(m.actuator_ctrlrange.T/RAD));print('range',np.rint(m.jnt_range[1:].T/RAD));print([m.actuator(i).name for i in range(15)])
 print('qpos range base')
 X=[];Z=[]
 for a in j:
  m,p,d=setupjob(a)
  z,t,q=step(m,p,d,U[k][:100],True)
  X.append(np.r_[gravity(t)[[-1]],].ravel().tolist()+[t[-1,2],*t[-1,7:]]);Z.append(q)
 Y=np.vstack(X)
 print(np.round(Y[:,:4],3))
 print(((Y[:,4:].max(0)-Y[:,4:].min(0))/RAD).round(2))
 Q=np.vstack(Z)
 print(np.rint(Q[:,7:].min(0)/RAD),np.rint(Q[:,7:].max(0)/RAD))
 q=Z[-1]
 for i in range(10,25):
  t=i*20-1;print(i*20,np.round(z[t:t+20,4:8].max(0)),np.round(q[t,12:17]/RAD,1),np.round(U[k][i,5:10]/RAD,1))
 for a,q in zip(j[-9:-1],Z[-9:-1]):
  x=read(R0/'out/paired_new'/(a['tag']+'_cad.json'));hit=next((l for k,l in x['hits'].items()if 'mouth' in k),None)
  if hit is not None and hit[0]<2000:
   print(a['tag'],np.round(q[hit,12:17]/RAD,1)[:6])
if __name__=='__main__':
 for k in sys.argv[1:]:test(k)
