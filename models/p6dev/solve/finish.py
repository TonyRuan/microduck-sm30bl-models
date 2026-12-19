from sim import *
from controller import commands,routes
sel=dict(ff=1,fb=1,back=0,right=1,fl=1)
def make(c):
 t=routes[c];l=t['turn_start'];r=t['rise_start']
 V=(np.load(K/'initial'/(c+'_land.npz'))['pick%d'%sel[c]]if c in sel else commands[c])[:r]
 d=setup(m,c);zz=step(d,V);assert zz[8]<1.e-7
 us={k:commands[k][-140:]for k in commands}
 us.update({key:ref(key)for key in ['ff','prone']})
 for p in sorted(here.glob('fit*.npy')):us[p.stem]=np.load(p)
 best=1e9
 for k,v in us.items():
  h=copy.copy(d);z=step(h,v)
  a,b,e,w=metrics(m,h)
  if a>.085 or abs(b-.20333)>.011 or e>.06 or w>.42 or z[3]>SPEED+1.e-5 or np.max(np.abs(np.diff(np.vstack([V[-1],v]),axis=0)))>6.82*RAD:continue
  val=z[8]+z[0]*1.1+.0009*z[10]+max(0,z[2]-7.7)*.14+.001*max(0,z[4]-220.)
  if val<best:best=val;ans=np.vstack((V,v)),dict(t,landing=sel.get(c),source=k);savez=z
 print(c,ans[1]['source'],np.round(savez[[0,2,8,10]],3),flush=True)
 return ans
if __name__=='__main__':
 with Pool(5)as pool:results=pool.map(make,list(commands))
 np.savez_compressed(K/'policies/commands.npz',**{k:a[0]for k,a in zip(commands,results)})
 save(K/'policies/routes.json',{k:a[1]for k,a in zip(commands,results)})
