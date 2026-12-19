from cut import *
from check import check
for s in sys.argv[1]:
 for frac in (59,38):
  solver=Shell(s,frac)
  for t in ([.45,.73,.9] if frac==59 else [.21,.4,.64]):
   print('start',s,frac,t,flush=True)
   w=solver.generate(t,debug=True)
   name='v'+str(frac)+'_'+str(round(t*100))
   try:solver.export(w,name);check(s,name,1.)
   except Exception as e:print(type(e),str(e),flush=True)
