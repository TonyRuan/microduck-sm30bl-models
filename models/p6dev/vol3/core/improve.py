from surface import *
from verify import batch
for k,ts in [('trunk',[.505,.517,.5205,.524])]:
 for t in ts:
  try:make(k,t)
  except:import traceback;traceback.print_exc()
 for t in ts:batch(here/'trial'/(k+'_%.4f'%t),0)
