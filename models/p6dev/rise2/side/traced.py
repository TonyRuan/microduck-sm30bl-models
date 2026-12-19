from side import *
if not (H/'trace.so').exists():
 t=(H/'sim.cc').read_text().replace('int lag,double*out)','int lag,double*out,double*q)').replace('mj_step(m,d);','mj_step(m,d);memcpy(q+k*22,d->qpos,sizeof(double)*22);')
 (H/'trace.cc').write_text(t)
 root=Path(mj.__file__).resolve().parent
 lib=next(x for x in root.glob('libmujoco*') if x.suffix=='.dylib' or '.so' in x.name)
 subprocess.check_call(['c++','-std=c++17','-shared','-fPIC','-O3','-I'+str(root/'include'),str(H/'trace.cc'),str(lib),'-Wl,-rpath,'+str(root),'-o',str(H/'trace.so')])
sim=ct.CDLL(str(H/'trace.so')).sim
sim.restype=None;sim.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_int,ct.c_void_p,ct.c_double,ct.c_int,ct.c_void_p,ct.c_void_p]
import csv
rows=list(csv.DictReader(open('results.csv',encoding='utf-8-sig')))
def trajectory(tag,i):
 a=jobs[i];k=a['case'];key=a.get('g',235)
 if key not in models:models[key]=apparatus(a)
 m=models[key];m.geom_friction[m.geom_contype>0,0]=a.get('mu',.75)
 d=setup(m,k,a.get('pitch',0),a.get('roll',0))
 u=np.ascontiguousarray(np.load(tag+'.npz')[k],float)
 q=np.empty((len(u)*20,22));o=np.zeros(9)
 sim(m._address,d._address,len(u),u.ctypes.data,float(a.get('ratio',1)),int(a.get('lag',0)),o.ctypes.data,q.ctypes.data)
 want=next(r for r in rows if int(r['index'])==i and r['variant']==tag)
 assert abs(float(want['up_z'])-fwd(q[-1,3:7])[2])<1.e-9
 np.savez(H/'qlogs'/f'{tag}_{i:02d}_{k}.npz',qpos=q)
 print(tag,i,k,flush=True)
if __name__=='__main__':
 for i in [0,1,13,26,29]+[j for j in range(32)if j not in (0,1,13,26,29)]:
  for t in ['new','retain']:trajectory(t,i)
