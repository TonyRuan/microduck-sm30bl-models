from optimize import *
from verify import *
s=sys.argv[1];limits=(4.,4.5,5.,5.5,6.)
solve(s,(1.,.8),limits)
for lim in limits:
 p='energy_1.0_0.8_'+str(lim)
 verify(p,s,1.)
