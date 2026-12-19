from compare import *
import csv
mid=np.load('repair0.npy')
lands={'fr':np.load('repair1.npy'),'right':np.load('right_land.npy')}
fixed=np.load('adaptive.npz')['right']
for name,land in [('original',U['fr'][:100]),('both',lands['fr'])]:
  if name!=sys.argv[1]:continue
  seq=np.vstack([land,mid])
  np.savez(name+'.npz',fr=seq,right=fixed)
  logs=[]
  for i,a in enumerate(jobs):
   if a['case']!='fr':continue
   m=apparatus(a);d=setup(m,'fr',a.get('pitch',0),a.get('roll',0))
   x=step(m,d,seq[:100],a)
   y=step(m,d,seq[100:],a)
   logs.append(np.r_[i,fwd(d.qpos[3:7]),d.qpos[2],np.linalg.norm(d.qvel),y,x]);print(i,np.round(logs[-1][[1,3,5,7,11,12,14,15,16,20,21]],3),flush=True)
  np.save(name+'_fr.npy',logs)
