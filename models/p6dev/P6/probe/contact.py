import sys
from pathlib import Path
here=Path(__file__).resolve().parent
K=here.parent
sys.path.insert(0,str(K))
from core import *
import ctypes as ct,subprocess,copy,time
from multiprocessing import Pool
def compile():
 root=Path(mj.__file__).resolve().parent
 lib=next(x for x in root.glob('libmujoco*') if x.suffix=='.dylib' or '.so' in x.name)
 subprocess.check_call(['c++','-std=c++17','-shared','-fPIC','-O3','-I'+str(root/'include'),str(here/'contact.cc'),str(lib),'-Wl,-rpath,'+str(root),'-o',str(here/'seat_kernel.so')])
if __name__=='__main__':compile()
f=ct.CDLL(str(here/'seat_kernel.so')).sim
f.restype=None;f.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_int,ct.c_void_p,ct.c_void_p,ct.c_void_p,ct.c_void_p]
m=load();st=m.key_ctrl[0].copy()
m.geom_friction[m.geom_contype>0,0]=.75
# Retain all other stops. Move only these three limit faces out of the experiment.
for k in (3,6):m.jnt_range[k,0]-=30*RAD
m.jnt_range[13,1]+=30*RAD
from controller import commands,routes
def step(d,U,p):
 U=np.ascontiguousarray(U,dtype=np.float64);p=np.array(p,dtype=np.float64)
 assert U.shape[1:]==(15,)and p.shape==(5,)
 out=np.empty(13);t=np.empty((len(U)*20,6))
 f(m._address,d._address,len(U),U.ctypes.data,out.ctypes.data,t.ctypes.data,p.ctypes.data)
 return out,t
starts={}
def test(job):
 c,contact,stiff,damp=job
 b,h=contact;param=[b,h,stiff,stiff,damp]
 if c not in starts:
  d=setup(m,c);r=routes[c]['rise_start'];z,t=step(d,commands[c][:r],param)
  starts[c]=copy.copy(d),t[:,:3].max(0)+[b,h,h]
 d,pos=starts[c];d=copy.copy(d);r=routes[c]['rise_start']
 assert max(pos-[b,h,h])<0
 U=commands[c][r:];z,t=step(d,np.vstack([U,np.tile(st,(50,1))]),param)
 err,height,v,om=metrics(m,d)
 good=bool(err<.0872 and abs(height-.20333)<.012 and v<.06 and om<.45)
 return dict(case=c,contact=contact,K=stiff,C=damp,stood=good,overlap_deg=np.maximum(0,t[:,:3].max(0)),peak_Nm=t[:,3:].max(0),other_stop_Nm=z[8],speed=z[2],driving=z[3],end=[err,height,v,om])
if __name__=='__main__':
 jobs=[(c,r,k,d)for c in POSES for r in [(55.,54.),(56.95,54.58),(54.6,53.6),(55.4,54.4)]for k,d in [(100,.18),(220,.3),(355,.43),(490,.56)]]
 with Pool(4)as p:out=p.map(test,jobs)
 save(here/'study.json',out)
 for r,k,d in dict.fromkeys((r,k,d)for c,r,k,d in jobs):
  rows=[a for a in out if a['K']==k and a['contact']==r];print(r,k,sum(x['stood']for x in rows),round(max(max(x['overlap_deg'])for x in rows),2),round(max(max(x['peak_Nm'])for x in rows),2))
