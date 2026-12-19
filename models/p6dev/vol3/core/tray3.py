from surface import *
from verify import batch
k='rear_tray'
for t in [.42,.46,.48,.5,.52]:
 try:make(k,t)
 except:import traceback;traceback.print_exc()
for t in [.42,.46,.48,.5,.52]:batch(here/'trial'/(k+'_%.4f'%t),0)
