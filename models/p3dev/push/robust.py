import numpy as np, mujoco as mj, cma, xml.etree.ElementTree as et
from mujoco.rollout import rollout
from pathlib import Path
import time,json,sys
D=Path(__file__).resolve().parent;S=D.parents[1]/'p2study/MicroDuck_P2/simulation';DEG=np.pi/180
class Engine:
 def __init__(self,xml=S/'balance.xml',rate=120):
  self.rate=rate
  tree=et.parse(xml);root=tree.getroot();root.remove(root.find('contact'));root.remove(root.find('sensor'))
  for e in root.findall('asset'):
   root.remove(e)
  for b in root.findall('.//body'):
   for g in b.findall('geom'):
    if g.get('class')!='sole_contact':b.remove(g)
  g=root.find('.//geom[@name="ground"]');g.attrib.pop('material',None)
  sensor=et.SubElement(root,'sensor')
  for k in ['subtreecom','subtreelinvel']:et.SubElement(sensor,k,body='torso')
  et.SubElement(sensor,'framezaxis',objtype='xbody',objname='torso')
  for s in ['left','right']:
   g=root.findall('.//geom[@class="sole_contact"]');z=[v for v in g if v.get('name').startswith(s)]
   ids=np.array([np.fromstring(i.get('pos'),sep=' ') for i in z])
   # choose rim and heel break contacts spanning both planar patches
   idx=np.unique([np.argmin(ids@np.array([a,b,c]))for a in [-1,-.2,-.03,.05,.2,1] for b in [-.2,.2]for c in [0.,1.]])
   for i in range(len(z)):et.SubElement(sensor,'framepos',objtype='geom',objname=z[i].get('name'))
  self.m=m=mj.MjModel.from_xml_string(et.tostring(root,encoding='unicode'));d=mj.MjData(m)
  mj.mj_resetDataKeyframe(m,d,0);mj.mj_step(m,d,nstep=600)
  self.u=d.ctrl.copy();self.origin=d.subtree_com[1].copy();self.up=d.xmat[1].reshape(3,3)[:,2]
  self.key=m.key_qpos[0,7:].copy()
  self.bounds=np.deg2rad(list(json.loads((S/'bounds.json').read_text()).values()))
  self.state=np.zeros(mj.mj_stateSize(m,mj.mjtState.mjSTATE_FULLPHYSICS))
  mj.mj_getState(m,d,self.state,mj.mjtState.mjSTATE_FULLPHYSICS)
  self.warm=d.qacc_warmstart.copy();self.data=mj.MjData(m)
  self.low=self.bounds[:,0]-self.key;self.high=self.bounds[:,1]-self.key
  self.maxdu=rate*.02*DEG
 def act(self,x,cutoff=33):
  N=len(x)
  # 6 active direction pairs: hip roll, hip pitch, knee, ankle, neck, head
  samples=np.array([-1,2,5,7,9,10,11,12,13,14,15,16,17,18,19,21,24,27,34])
  x=x.reshape(N,len(samples)-2,6);ext=np.zeros((N,len(samples),6));ext[:,1:-1]=x
  grid=np.arange(cutoff);idx=np.minimum(np.searchsorted(samples,grid,side='right'),len(samples)-1)
  f=np.minimum(1.,(grid-samples[idx-1])/(samples[idx]-samples[idx-1]))[None,:,None]
  v=(ext[:,idx-1]*(1-f)+ext[:,idx]*f)*np.array([1.4,5.,7.,5.,6.,6.])*DEG
  z=np.zeros((N,cutoff,15));z[:,:,1:7]=v;z[:,:,11:15]=-v[:,:,:4]
  z=np.clip(z,self.low,self.high);prev=np.zeros((N,15))
  for i in range(cutoff):prev=z[:,i]=prev+np.clip(z[:,i]-prev,-self.maxdu,self.maxdu)
  return self.u+z
 def evaluate(self,u,linear=False,strict=0.):
  n=len(u);m=self.m;ii=np.arange(n)
  inp=np.repeat(u,20,axis=1)
  if linear:
   dv=np.diff(u,axis=1,prepend=np.broadcast_to(self.u,(n,1,15)))
   inp-=np.repeat(dv,20,axis=1)*np.tile(np.arange(19,-1,-1)*.05,u.shape[1])[None,:,None]
  q,s=rollout(m,self.data,self.state,inp,initial_warmstart=self.warm)
  mot=q[:,:,8:23];vel=q[:,:,29:44]
  tau=(inp-np.concatenate([np.broadcast_to(self.key,(n,1,15)),mot[:,:-1]],axis=1))*m.actuator_gainprm[:,0] - np.concatenate([np.zeros((n,1,15)),vel[:,:-1]],axis=1)*(-m.actuator_biasprm[:,2])
  over=np.max(np.maximum(mot-self.bounds[:,1],self.bounds[:,0]-mot),axis=(1,2))
  speed=np.max(abs(vel),axis=(1,2));drive=np.max(abs(vel)*(tau*vel>0),axis=(1,2))
  lift=np.min(s[:,:,11::3],axis=2)*1e3-.25;xy=np.linalg.norm(s[:,:,:2]-self.origin[:2],axis=2)*1000
  tilt=np.linalg.norm(s[:,:,6:9]-self.up,axis=2)
  vz=s[:,:,5];dh=np.max(vz,axis=1)
  air=lift>.005
  B,J=np.where(np.diff(np.pad(air,((0,0),(1,1))).astype(int))==1)
  _,E=np.where(np.diff(np.pad(air,((0,0),(1,1))).astype(int))==-1)
  win=np.arange(83)
  idx=np.minimum(J[:,None]+win,u.shape[1]*20-1)
  mask=idx<E[:,None];dur=E-J
  z=s[:,:,2]
  rise=np.max(1000*(z[B[:,None],idx]-z[B,J][:,None])*mask,axis=1)
  clear=(lift[B[:,None],idx]*mask).max(1)
  vals=10*rise+4.4*np.minimum(clear,8)+.12*np.minimum(dur,85)+24*vz[B,J]
  vals*=np.minimum(1.,dur/26.)*np.minimum(1.,clear/.45)
  best=np.zeros(n)
  np.maximum.at(best,B,vals)
  h=np.max(lift,axis=1)
  punch=np.max(vz*np.clip(lift/.05,0,1),axis=1)
  seconds=np.sum(air,axis=1)*.001
  quality=best+2*dh+3*punch
  quality-=.03*np.any(np.abs(tau)>.96,axis=2).sum(1)
  quality-=1.5*np.maximum(abs(tau).max((1,2))-1.3,0.)
  quality-=.01*np.any(np.abs(tau[:,:,[4,14]])>.96,axis=2).sum(1)
  quality-=(130+150*strict)*np.maximum(0,tilt.max(1)-.105)+(230+250*strict)*np.maximum(0,tilt[:,-1]-.026)
  quality-=(10+15*strict)*np.linalg.norm(s[:,-1,3:6],axis=1)+(.10+.05*strict)*xy.max(1)+(.03+.06*strict)*xy[:,-1]
  quality-=(240+1800*strict)*np.maximum(0,over+.0005)+(10+18*strict)*np.maximum(0,speed-6.35)+(5+10*strict)*np.maximum(0,drive-4.50)
  return np.array([quality,punch,h,seconds,dh,np.rad2deg(over),np.rad2deg(tilt.max(1)),np.rad2deg(tilt[:,-1]),speed,drive,xy[:,-1]]).T
def initial(rate,kind):
 x=np.zeros((17,6));knots=np.array([2,5,7,9,10,11,12,13,14,15,16,17,18,19,21,24,27])
 u=np.load(D.parents[1]/'p2study/push/final.npz')['u']
 u0=u[-1];x[:,:4]=(u[knots,1:5]-u0[1:5])/DEG/np.array([1.4,5.,7.,5.])
 if kind:
  q=np.interp(knots,[-1,5,8,13,16,19,26],[0,10,9,-5,1,5,0])
  x[:,2]=q/7;x[:,1]=q*.44/5;x[:,3]=np.interp(knots,[-1,5,8,10,14,18,26],[0,4,4,-2,8,-3,0])/5
  x[:,4]=np.interp(knots,[-1,5,8,13,16,19,27],[0,-4,-5,6,-2,1,0])/6
  x[:,5]=np.interp(knots,[-1,5,8,13,16,19,27],[0,3,6,-4,3,0,0])/6
 return x
def launch(rate,kind,name,ng=55,start=None,sig=.35,both=False,xml=None):
 t=time.time();e=Engine(**(dict(xml=Path(xml)) if xml else {}),rate=rate)
 x=initial(rate,kind) if not start else np.load(D/(start+'.npz'))['x']
 es=cma.CMAEvolutionStrategy(x.ravel(),sig,dict(popsize=17,seed=4232+kind,verbose=-9))
 best=-1e6;log=[]
 for j in range(ng):
  pop=es.ask()
  if j==0:pop[0]=x.ravel()
  u=e.act(np.array(pop))
  strict=1. if start else .2
  a=e.evaluate(u,False,strict)
  if both:
   b=e.evaluate(u,True,strict)
   val=.15*(a[:,0]+b[:,0])+.70*np.minimum(a[:,0],b[:,0])
   if kind in [19,20,22,23]:
    f=e.m.actuator_forcerange
    f[:]=[-.8825985,.8825985]
    c=e.evaluate(u,True,strict)
    f[:]=[-.980665,.980665]
    val=.63*val+.37*c[:,0]
   a[:,0]=val
  es.tell(pop,-a[:,0])
  for i in np.argsort(-a[:,0])[:3]:log.append([a[i,0],pop[i],a[i]])
  top=np.argmax(a[:,0])
  if a[top,0]>best:
   best=a[top,0]
   print(name,j,round(time.time()-t,1),a[top].round(4),b[top].round(4) if both else '',flush=True)
   np.savez(D/(name+'.npz'),x=pop[top],act=e.act(np.array(pop)[top:top+1],48)[0],res=a[top],rate=rate)
  if j%10==4 or j==ng-1:
   vals=sorted(log,key=lambda b:-b[0])[:100]
   np.savez(D/(name+'_all.npz'),x=np.array([v[1]for v in vals]),z=np.array([v[2]for v in vals]))
if __name__=='__main__':
 launch(int(sys.argv[1]),int(sys.argv[2]),sys.argv[3],int(sys.argv[4]),sys.argv[5]if len(sys.argv)>5 else None,float(sys.argv[6])if len(sys.argv)>6 else .35,len(sys.argv)>7,sys.argv[7])
