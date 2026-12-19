"""Sensitivity to the three actual contact angles and their effective stiffness on the updated mass model."""
from retune import *
with np.load(here/'commands.npz')as a:U={k:a[k]for k in a.files}
J=read(here/'routes.json')
def trial(job):
 k,b,h,s,c=job;r=J[k]['rise_start'];u=U[k];p=[55.025+b,54.025+h,s,s,c]
 if k not in contact.starts:
  d=setup(m,k);z,t=contact.step(d,u[:r],p)
  contact.starts[k]=d,t[:,:3].max(0)+[p[0],p[1],p[1]]
 d0,pos=contact.starts[k];d=copy.copy(d0)
 if max(pos-[p[0],p[1],p[1]])>=0:d=setup(m,k);contact.step(d,u[:r],p)
 z,t=contact.step(d,np.vstack([u[r:],np.tile(m.key_ctrl[0],(55,1))]),p)
 err,height,v,om=metrics(m,d);good=bool(err<.0872 and abs(height-.20333)<.012 and v<.06 and om<.45)
 peak=t[:,3:].max(0)
 max_angle=t[:,:3].max(0)+[p[0],p[1],p[1]]
 return dict(case=k,angle_shift=[b,h],K=s,C=c,final_pose=good,angles=max_angle,secondary=bool(any(max_angle>[56.948,54.578,54.578])),peak_Nm=peak,other_stop=z[8],max_speed=z[2])
if __name__=='__main__':
 jobs=[(k,b,h,s,c) for b,h in [(0,0),(-.2,.2),(.2,-.2),(.2,.2),(-.2,-.2)] for s,c in [(100,.18),(160,.25),(220,.30),(355,.43)]for k in POSES]
 with Pool(4)as p:out=p.map(trial,jobs)
 save(here/'robust.json',out)
 for s in (100,160,220,355):
  a=[j for j in out if j['K']==s];print(s,sum(y['final_pose']for y in a),len(a),sum(y['secondary']for y in a),max(max(y['peak_Nm'])for y in a))
