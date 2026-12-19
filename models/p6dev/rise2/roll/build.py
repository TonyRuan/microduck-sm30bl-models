import mujoco as mj
from pathlib import Path
import subprocess
def make():
 here=Path(__file__).resolve().parent
 src=(here/'../../P6/probe/contact.cc').read_text()
 src=src.replace('double *p){','double *p,double *qout){').replace('  memcpy(d->ctrl,targets+15*k,sizeof(double)*15);','').replace('double vel[15];','if(j==int(p[5])) memcpy(d->ctrl,targets+15*k,sizeof(double)*15);double vel[15];')
 src=src.replace('-MOM*clamp((1+r)*3.,.0001,1.);','-min(p[6],MOM*clamp((1+r)*3.,.0001,1.));').replace('=MOM*clamp((1-r)*3.,.0001,1.);','=min(p[6],MOM*clamp((1-r)*3.,.0001,1.));')
 src=src.replace('mj_step(m,d);','''mj_step(m,d);
   double hx=0;
   for(int ci=0;ci<d->ncon;ci++) {
    int a=d->contact[ci].geom1,b=d->contact[ci].geom2;
    if(a*b==0&&m->geom_bodyid[a+b]>=7&&m->geom_bodyid[a+b]<=11){double f[6];mj_contactForce(m,d,ci,f);hx+=f[0];}
   }
   memcpy(qout+step*23,d->qpos,22*sizeof(double));qout[step*23+22]=hx;
 ''')
 (here/'roll.cc').write_text(src)
 root=Path(mj.__file__).resolve().parent
 lib=next(x for x in root.glob('libmujoco*') if x.suffix=='.dylib' or '.so' in x.name)
 subprocess.check_call(['c++','-std=c++17','-shared','-fPIC','-O3','-I'+str(root/'include'),str(here/'roll.cc'),str(lib),'-Wl,-rpath,'+str(root),'-o',str(here/'kernel.so')])
if __name__=='__main__':make()
