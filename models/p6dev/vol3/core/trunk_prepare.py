from surface import *
from extract import trim_pinches
k='trunk';T=align(k)
def make_base(e=.025):
 b=keel.keel(solid(orig(k)),allowance=e,simplify=False)
 for h in ports(k)[-1]['holes']:b-=keel.pin(3.08,np.array(h),np.array([0,0,-1]),3.53,6.35)
 for punch in plugs.tool(.615):b-=punch
 for side in ['left','right']:
  b-=hornfit.sweep(side,.66)
  for q in ['cheek','fork']:b-=coupled.shell(side,q,.61)
 return largest(b)
if __name__=='__main__':
 for e in [.035,.057,.095,.146]:
  b=make_base(e)
  print('preprocess',e,b.volume(),flush=True)
  for tol in [0,.0007,.003]:
   c=b.simplify(tol)if tol else b
   m=trim_pinches(c,T)
   if not (good(m)and good(asstl(m))and good(asstl(m.copy().apply_transform(T)))):
    print(e,tol,m.is_volume,m.body_count,len(m.faces),flush=True);continue
   print(e,tol,'works',len(m.faces),m.volume,flush=True)
   o=solid(orig(k));d=solid(asstl(m))
   print('lands',max(abs((d^a).volume()-(o^a).volume())for a,f in hardware(k)),'entry',max(abs((d^f).volume())for a,f in hardware(k)),'gaps',plugs.axis_clearance(asstl(m)),flush=True)
   if max(abs((d^a).volume()-(o^a).volume())for a,f in hardware(k))<.001:
    np.savez_compressed(here/'data/trunk_clean.npz',vertices=m.vertices,faces=m.faces)
    sys.exit()
