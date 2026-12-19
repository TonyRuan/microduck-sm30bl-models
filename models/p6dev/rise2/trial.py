from engine import *
sys.path.insert(0,'P6R')
import recovery as rec
def rollout(a,outfolder,record=True):
 m,p,d=setupjob(a);ctrl=rec.Controller(m,d)
 segs=[];z=[];q=[];states=[]
 for j in range(3):
  u,s=ctrl.act(d)
  if ctrl.abort:break
  v=ctrl.u[ctrl.i-1:];segs.append(s);ctrl.i+=len(v)-1
  y,x,h=step(m,p,d,v,True);z.append(y);states.append(x);q.append(h)
  if s=='front':break
 y,x,h=step(m,p,d,np.tile(m.key_ctrl[0],(625-ctrl.i+int(ctrl.abort),1)),True);z.append(y);states.append(x);q.append(h)
 z=np.vstack(z);q=np.vstack(q);x=np.vstack(states)
 g=gravity(x);up=fwd(m.key_qpos[0,3:7]);f=z[19::20]
 good=(np.linalg.norm(g-up,axis=1)<.0872)&(abs(x[:,2]-m.key_qpos[0,2])<.012)&(np.linalg.norm(x[:,22:25],axis=1)<.06)&(np.linalg.norm(x[:,25:28],axis=1)<.45)&(np.min(f[:,4:6],axis=1)>3)&(f[:,6:8].sum(1)<1)
 if record:np.savez(outfolder/(a['tag']+'.npz'),qpos=q[:min(len(q),int(ctrl.i*20)+250)])
 i=ctrl.info['turn_start'];r=ctrl.info['rise_start'];end=100
 return dict(tag=a['tag'],case=a['case'],stable=bool(good[-50:].all()),reject=bool(ctrl.abort),seat=z[2000:,:3].max(),extra=z[2000:,3].max(),speed=z[2000:,8].max(),pre=z[:2000,:4].max(),head=max(np.convolve(z[2000:,6],np.ones(5)*.2,'valid')),h0=max(np.convolve(z[:2000,6],np.ones(5)*.2,'valid')),up=g[i-1],entry=g[r-1],sec=z[:,11].max(),log=ctrl.log)
def one(args):
 i,a,k=args
 return rollout(dict(a,tag=a['case']+str(i)),root/k)
if __name__=='__main__':
 k=sys.argv[1];(root/k).mkdir(exist_ok=True)
 with Pool(5)as pool:A=pool.map(one,[(i,a,k)for i,a in enumerate(dev())],chunksize=1)
 save(root/k/'report.json',A)
 for c in POSES:
  a=[v for v in A if v['case']==c]
  print(c,sum(x['stable']for x in a),sum(x['reject']for x in a),np.round(np.mean([[x['head'],x['extra'],x['speed'],x['seat']]for x in a],0),2))
