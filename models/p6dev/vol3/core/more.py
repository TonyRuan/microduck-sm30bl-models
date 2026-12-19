from surface import *
from verify import run,batch
for k,ts in [('trunk',[.322,.345,.36,.39]),('right_roll_pitch',[.62,.66,.70,.74])]:
 for t in ts:
  try:make(k,t)
  except:import traceback;traceback.print_exc()
 for t in ts:batch(here/'trial'/(k+'_%.4f'%t),0)
