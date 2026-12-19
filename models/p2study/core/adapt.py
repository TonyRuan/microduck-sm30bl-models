from build import *
text=(S/'verify.py').read_text()
text=text[:text.index('def randomized')]
text=text.replace("D=Path(__file__).resolve().parent;O=D.parent/'checks';O.mkdir(exist_ok=True)", """D=Path(__file__).resolve().parent;O=D.parent/'results';O.mkdir(exist_ok=True)
import math""")
text=text.replace('jitter=0):','jitter=0,tc=2):')
text=text.replace('  m.actuator_forcerange[:]*=ratio',"""  m.actuator_forcerange[:]*=ratio
  for i in range(m.ngeom):
   if '_sole_' in m.geom(i).name:m.geom_solref[i,0]=tc*.001""")
text=text.replace("  r.pitch_trim=12.7 if case in ('balance','narrow','pose')else 14.","  r.pitch_trim=12.7")
text=text.replace(' def sample(self)',"""  self.sid=[m.body(s+'_ankle_link').id for s in ('left','right')]
  self.nosole=0;self.shell=0
 def advance(self,m,d,tmp):
  mj.mj_step(m,d)
  for s,site in enumerate(self.site_ids):
   mj.mj_objectVelocity(m,d,mj.mjtObj.mjOBJ_SITE,site,self.spatial[s],0)
  for i,c in enumerate(d.contact):
   a,b=c.geom
   if self.ground not in (a,b):continue
   g=b if a==self.ground else a
   mj.mj_contactForce(m,d,i,self.buffer)
   f=max(0.,self.buffer[0])
   if g not in self.foot:self.nosole=max(self.nosole,f);continue
   if m.geom(g).name.endswith('shell'):self.shell=max(self.shell,f)
   j=self.foot[g];x,y,z=c.pos-d.site_xpos[self.site_ids[j]]
   wx,wy,wz,vx,vy,_=self.spatial[j]
   tmp[j,0]+=f
   tmp[j,1]+=f*math.hypot(vx+wy*z-wz*y,vy+wz*x-wx*z)
   tmp[j,2]+=f*(c.pos[0]-d.xpos[self.sid[j],0])
   tmp[j,3]=max(tmp[j,3],-c.dist)
   tmp[j,4]+=f*(c.pos[1]-d.xpos[self.sid[j],1])
 def sample(self)""")
text=text.replace('case,profile,ratio,lag,mu,grams,jitter=job','case,profile,ratio,lag,mu,grams,jitter,tc=job\n hist=np.zeros((seconds*1000,2,5))')
text=text.replace('mj.mj_step(m,d);k=j*20+i;', 'k=j*20+i;e.advance(m,d,hist[k]);')
text=text.replace(' if save_trace:\n  file=case',""" hist=hist[:k+1]
 F,sl,dx,pen,dy=hist.transpose(2,0,1);mask=F>3
 ia=[4,14];ik=[3,13];ip=[2,12];ir=[1,11]
 result.update(tc=tc,ss=1e3*(sl[mask]/F[mask]).mean() if mask.any() else 0.,fs=1e3*sl.sum()/max(1,F.sum()),fmax=F.max(),penetration_mm=pen.max()*1e3,other_N=e.nosole,shell_N=e.shell,positive_sat=100*(sat&(power>=0)).any(1).mean(),brake_sat=100*(sat&(power<0)).any(1).mean(),positive_peak=abs(demand[power>=0]).max(),drive99=max(np.quantile(np.where(power>0,abs(demand),0),.99,axis=0)))
 for tag,ix in [('ak',ia),('kn',ik),('hp',ip),('roll',ir)]:
  result[tag]=dict(rms=max(rms[ix]),p99=max(np.quantile(abs(demand[:,ix]),.99,axis=0)),peak=abs(demand[:,ix]).max(),sat=100*sat[:,ix].any(1).mean(),speed=abs(v[:,ix]).max(),brake_samples=int((sat[:,ix]&(power[:,ix]<0)).sum()),sat_samples=int(sat[:,ix].sum()))
 if save_trace:
  file=case""")
text=text.replace("file=case+'_'+profile;", "file=case.split('/')[-1]+'_'+profile;")
text=text.replace("t=t,qpos=qpos,ctrl=", "contact=hist,t=t,qpos=qpos,ctrl=")
text+= '''
if __name__=='__main__':
 import argparse
 p=argparse.ArgumentParser()
 p.add_argument('case',nargs='?',default='balance');p.add_argument('--profile',default='tuned')
 p.add_argument('--tc',type=float,default=2);p.add_argument('--ratio',type=float,default=1)
 p.add_argument('--lag',type=int,default=0);p.add_argument('--seconds',type=int,default=20)
 p.add_argument('--seed',type=int,default=None);p.add_argument('--trace',action='store_true')
 a=p.parse_args()
 result=run((a.case,a.profile,a.ratio,a.lag,.75,0,0,a.tc),a.trace,a.seconds,a.seed)
 print(json.dumps(result,ensure_ascii=False,indent=2))
'''
(D/'replay.py').write_text(text)
