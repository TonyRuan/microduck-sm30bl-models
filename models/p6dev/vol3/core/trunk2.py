from surface import *
from verify import run,batch
for k,ts in [('trunk',[.49,.525,.55,.58])]:
 for t in ts:
  try:make(k,t)
  except:import traceback;traceback.print_exc()
 for t in ts:batch(here/'trial'/(k+'_%.4f'%t),0)
