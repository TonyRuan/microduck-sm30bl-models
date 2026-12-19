"""Second topology run: protect broad ground/contact patches, include side falls, high-retention targets."""
from solve import *
import solve
class Hard(Domain):
 def __init__(self,name):
  super().__init__(name)
  if self.kind=='thigh':
   self.impacts=[(-48.,158.),(-48.,92.),(23.,141.),(-63.,126.),(-25.,158.)]
   self.free=self.free.buffer(-1.12)
   for loc in self.impacts:
    self.free=self.free.difference(sh.Point(*loc).buffer(4.5))
  if self.kind=='foot':
   for loc in [(-75,61),(-75,94),(-46,52),(-46,105),(-1.5,64),(-1.5,94),(-75.5,78),(-.4,78)]:
    self.free=self.free.difference(sh.Point(*loc).buffer(5.55))
 def bc(self,xyz,h):
  free,F,patches=super().bc(xyz,h)
  if self.kind=='thigh':
   x,y,z=xyz.T
   for x0,z0 in self.impacts:
    patch=(np.hypot(x-x0,z-z0)<3.4)&(y>=126.5)
    assert patch.sum()>=5
    patches.append(int(patch.sum()))
    f=np.zeros_like(xyz);f[patch,1]=1./patch.sum();F=np.column_stack([F,f.ravel()])
  return free,F,patches
robust_params={'thigh':(1.07,.73,3.55),'foot':(1.41,.80,4.5),'shin':(1.49,.81,4.0)}
if __name__=='__main__':
 solve.Domain=Hard
 for n in sys.argv[1:]:optimize(n,*robust_params[n.split('_')[1]],steps=48,prefix='robust')
