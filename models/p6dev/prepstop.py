from pathlib import Path
R=Path('P6/probe');R.mkdir(exist_ok=True);s=Path('solve/run.cc').read_text().replace('double *trace){','double *trace,double *p){')
s=s.replace('   mj_step(m,d);','''   for(int j=0;j<3;j++){
     int id=j==0?5:j==1?2:12;double a=j==2?-1.:1.;
     double x=-a*d->qpos[7+id]-(j==0?p[0]:p[1])*RAD;
     double v=-a*vel[id],stiff=j==0?p[2]:p[3];
     double f=x>0?max(0.,stiff*x+p[4]*v):0.;
     d->qfrc_applied[6+id]=a*f;
     trace[step*6+j]=x/RAD;
     trace[step*6+j+3]=f;
   }
   mj_step(m,d);''')
s=s[:s.index('   if(trace){')]+'''  }
 }
 out[0]=over/RAD;out[1]=axis;out[2]=speed;out[3]=drive;out[4]=peak;out[5]=sat;out[6]=hard/RAD;out[7]=e;out[8]=rmax;out[9]=r2;out[10]=r1;out[11]=hs;out[12]=ns;
}
'''
(R/'contact.cc').write_text(s)
x=Path('solve/sim.py').read_text().replace("here.parent/'P6'","here.parent").replace('run.cc','contact.cc').replace('run.so','contact.so').replace('ct.c_void_p]\n','ct.c_void_p,ct.c_void_p]\n')
x=x[:x.index('def step(')]
(R/'contact.py').write_text(x)
