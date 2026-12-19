"""Evaluate selected landing actions over existing development model and save trajectories for mesh tests."""
from choose import *
def candidate(k,ix):
 if ix==-1:return U[k][:100]
 return actions(k,np.load(k+'_train.npz')['x'][ix])
def collect(job):
 k,i,ix=job;a=data(k)[i];m,p,d=setupjob(a);u=candidate(k,ix);z,t,q=step(m,p,d,u,True)
 name=k+str(ix)+'_'+str(i)
 dest=Path('aud');dest.mkdir(exist_ok=True)
 if ix!=-1:np.savez(dest/(name+'.npz'),qpos=q)
 peak=lambda v:np.convolve(v,np.ones(5)/5,'valid').max()
 f=peak(z[:,6]);t0=peak(z[:,4:8].sum(1))
 stats=dict(case=k,i=i,ix=ix,head_5N=f,total_5N=t0,stopNm=z[:,:4].max(),yaw_lo=q[:,14].min()/RAD,yaw_hi=q[:,14].max()/RAD,roll_lo=q[:,15].min()/RAD,roll_hi=q[:,15].max()/RAD,v=z[:,8].max(),slew=abs(np.diff(np.vstack((m.key_ctrl[0],u,U[k][100:101])),axis=0)).max()/RAD,gx=gravity(t)[-1,0],gy=gravity(t)[-1,1])
 return stats
def report(k,ix):
 rows=[collect((k,i,ix))for i in range(24)]
 with open(k+str(ix)+'.csv','w')as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 print(k,ix)
 for subset in (rows,rows[15:23]):
  print({n:np.percentile([row[n]for row in subset],[0,50,100]).round(2).tolist()for n in list(rows[0])[3:]})
if __name__=='__main__':
 for s in sys.argv[1:]:report(s[:2],int(s[2:]))
