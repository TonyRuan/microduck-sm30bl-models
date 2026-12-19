from surface import *
from verify import batch
k='rear_tray'
for t in [.588,.638,.688,.738,.77]:
 try:make(k,t)
 except:import traceback;traceback.print_exc()
for t in [.588,.638,.688,.738,.77]:batch(here/'trial'/(k+'_%.4f'%t),0)
