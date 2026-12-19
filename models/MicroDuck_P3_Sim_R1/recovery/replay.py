from search import *
def steps(m,x,rate,mouth=2,hold=80):
 a=[]
 for i,row in enumerate(x):
  g=make(np.array(row[:5]),m)
  if mouth is not None:g[9]=mouth*DEG
  a+=[g]*round(row[5]*50)
 return a+[m.key_ctrl[0].copy()]*hold
def runpath(m,d,x,rate,mouth=2,hold=80,sk=0):
 out=[]
 for j,t in enumerate(steps(m,x,rate,mouth,hold)):
  run(m,d,d.ctrl+np.clip(t-d.ctrl,-rate*DEG*.02,rate*DEG*.02),.02)
  out.append(d.qpos.copy())
  if sk and j%sk==sk-1:
   print(j+1,*[round(v)for v in [1e3*d.qpos[2],np.arctan2(-rot(d.qpos[3:7])[0],rot(d.qpos[3:7])[2])/DEG,d.qvel[4],1e3*d.subtree_com[1,2],d.xipos[10,2]*1000]],np.round(d.qpos[9:14]/DEG).astype(int),','.join(a.removeprefix('col_').replace('right','R').replace('left','L')for a in contacts(m,d)if '_sole'not in a)[:30])
 return np.asarray(out)
if __name__=='__main__':
 f=sys.argv[1];_,source,rate,*_=f.split('_')
 m=load()
 for case in sys.argv[2:] or [source]:
  d=setup(m,case);run(m,d,d.ctrl,2)
  q=runpath(m,d,read(f)['x'],int(rate),sk=4 if len(sys.argv)==2 else 0)
  print(f,case,*describe(m,d))
  np.savez(f+'.npz',qpos=q)
