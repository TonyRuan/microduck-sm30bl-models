"""Feedback and toolchain tests. Discrete output, delays and link mass are independent perturbations."""
import verify as v, numpy as np, sys
from verify import mj,D,O
class Variant(v.Test):
 par={}
 def __init__(self,*args,**kwargs):
  super().__init__(*args,**kwargs)
  m,d=self.model,self.data;z=self.par
  if z.get('light') or z.get('link'):
   f=z.get('light',1.);link=z.get('link',1.)
   m.body_mass[1:]*=f;m.body_inertia[1:]*=f
   for side in ['left','right']:
    for end in ['ankle','knee']:
     b=m.body(side+'_'+end+'_link').id
     m.body_mass[b]*=link;m.body_inertia[b]*=link
   mj.mj_setConst(m,d);mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
   self.origin=d.subtree_com[1].copy();self.r.reset(d);self._measure()
  if 'quant' in z:
   fn=self.r.act;step=2*np.pi/4096
   def cmd(data):
    tar=fn(data);jump=np.rint(tar/step)*step
    limit=np.radians(120)*.02
    return np.clip(jump,np.ceil((data.ctrl-limit)/step)*step,np.floor((data.ctrl+limit)/step)*step)
   self.r.act=cmd
def trial(t):
 c,p,n,z=t;Variant.par=z;v.Test=Variant
 x=v.run((c,p,z.get('ratio',1.),z.get('lag',0),z.get('mu',.75),z.get('grams',0),z.get('vy',0),z.get('tc',2)),False,n,z.get('seed',8765))
 return dict(test=z,**x)
def jobs(c,p,n):
 return [(c,p,n,z)for z in [{},{'lag':5},{'lag':10},{'ratio':.85},{'ratio':.9,'lag':5},{'lag':-10,'seed':8776},{'lag':-10,'seed':8785},{'ratio':.8},{'quant':1},{'quant':1,'lag':5},{'quant':1,'lag':-5},{'tc':4},{'tc':6},{'light':1.03},{'light':.97},{'link':1.06},{'link':.94},{'mu':.5},{'mu':1.},{'grams':30},{'grams':-30}]]
if __name__=='__main__':
 c,p,n=sys.argv[1:4];N=int(n);J=jobs(c,p,N)
 with v.mp.Pool(int(sys.argv[4])if len(sys.argv)>4 else 4)as pool:a=pool.map(trial,J,chunksize=1)
 v.save(O/('bench_'+c+'_'+p+'_'+n+'.json'),a)
